"""Isolated ROS/CLI/Python operations. Only the runner admits hardware mutations."""

import argparse
import importlib.util
import json
import math
import signal
import sys
from dataclasses import asdict
from pathlib import Path

from .capture import records
from .clouds import digest
from .effects import ROI_UNCHANGED
from .process import STOP_S, run
from .profile import SETTINGS, Profile, validate_setting

#: Allowance for ROS executor, node and context shutdown after the driver stops.
SHUTDOWN_MARGIN_S = 5


def interrupt_grace_s(limits):
    """Worst-case cleanup once the runner interrupts a worker.

    The interrupted bounded command is stopped first. A disruption's `finally`
    then runs its restore hook, bounded by command_s, which may itself need
    stopping. Last, the probe stops the driver's own session and drains its log.
    The runner must wait at least this long before escalating to SIGTERM, or the
    driver is orphaned still holding the sensor's UDP port.
    """
    from .ros_probe import CLOSE_S

    return STOP_S + limits["command_s"] + STOP_S + CLOSE_S + SHUTDOWN_MARGIN_S


def control_module(profile):
    source = Path(profile.data["nebula_source"]) / "scripts" / "seyond_config.py"
    spec = importlib.util.spec_from_file_location("seyond_control_under_test", source)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def snapshot(profile):
    module = control_module(profile)
    ip = profile.parameters["sensor_ip"]
    return dict(
        device=asdict(module.read_device_info(ip)),
        config=asdict(module.read_config_info(ip)),
        status=asdict(module.read_status_info(ip)),
    )


def cli(profile, directory, args):
    command = [
        profile.data["python"],
        str(Path(profile.data["nebula_source"]) / "scripts/seyond_config.py"),
        "--sensor-ip",
        profile.parameters["sensor_ip"],
        # get_model answers with a letter the vendor SDK only partly names, so
        # the profile states the model and its published limits are enforced.
        "--sensor-model",
        profile.data["model"],
        *args,
    ]
    run(command, Path(directory) / "cli.log", profile.limits["command_s"], cwd=directory)


def assert_settings(actual, expected):
    for name, value in expected.items():
        got = actual.get(name)
        if isinstance(value, (float, int)) and not isinstance(value, bool):
            if got is None or not math.isfinite(float(got)) or abs(float(got) - value) > 1e-4:
                raise AssertionError(f"{name}: requested {value!r}, read back {got!r}")
        elif got != value:
            raise AssertionError(f"{name}: requested {value!r}, read back {got!r}")


def setting_args(settings, model=None):
    if not settings or set(settings) - SETTINGS.keys():
        raise ValueError("Only measurement settings can be changed by this helper")
    for name, value in settings.items():
        validate_setting(name, value, model)
    return [
        part
        for key, value in settings.items()
        for part in ("--" + key.replace("_", "-"), str(value))
    ]


def decode(profile, capture, *, batch_size=1, serialized=False):
    from nebula_msgs.msg import NebulaPackets
    from nebula_py import SeyondDecoder
    from rclpy.serialization import deserialize_message, serialize_message

    decoder = SeyondDecoder(profile.parameters)
    results, pending = [], []

    def feed():
        message = NebulaPackets(packets=pending.copy())
        decoded = (
            decoder.decode(serialize_message(message), "nebula_msgs/msg/NebulaPackets")
            if serialized
            else decoder.decode(message)
        )
        if decoded.errors:
            raise AssertionError(
                f"Python decoder rejected captured sensor packets: {decoded.errors}"
            )
        for item in decoded:
            if item.lost_packets is not None or item.keep_mask is not None:
                raise AssertionError("Seyond output loss/mask contract changed")
            results.append(digest(item.pointcloud))
        pending.clear()

    for data in records(capture, profile.capture_bytes):
        message = deserialize_message(data, NebulaPackets)
        for packet in message.packets:
            pending.append(packet)
            if len(pending) >= batch_size:
                feed()
    if pending:
        feed()
    if len(results) < profile.limits["min_clouds"]:
        raise AssertionError("Not enough complete captured frames for offline acceptance")
    decoder.reset()
    if len(decoder.decode(NebulaPackets())) != 0:
        raise AssertionError("Reset retained an emitted frame")
    try:
        decoder.decode(b"", "unsupported/type")
    except (ValueError, TypeError):
        pass
    else:
        raise AssertionError("Unsupported CDR message type was accepted")
    return results


def observe(
    profile,
    directory,
    parameters=None,
    *,
    duration=None,
    capture=False,
    late=False,
    active=False,
    launch=False,
):
    from .ros_probe import RosProbe, flag

    overrides = dict(parameters or {})
    if active:
        overrides["setup_sensor"] = True
    with RosProbe(
        profile, directory, overrides, capture=capture, clouds=not late, launch=launch
    ) as probe:
        if late:
            probe.spin(profile.limits["late_subscriber_s"])
            if probe.counts:
                raise AssertionError("Unexpected clouds before subscription")
            probe.subscribe_clouds()
        probe.until(probe.publishing_all, profile.limits["discovery_s"])
        if probe.params.get("time_sync") == "PTP":
            probe.until(
                lambda: flag(probe.diag, "ptp_locked") is True, profile.limits["recovery_s"]
            )
        # Exclude discovery and warmup from throughput and RSS-growth measurement.
        probe.reset_measurement()
        probe.reset_rss()
        probe.spin(duration or profile.limits["observe_s"])
        probe.assert_stream()
        if probe.params.get("time_sync") == "PTP" and flag(probe.diag, "ptp_locked") is not True:
            raise AssertionError("PTP lock was lost during normal observation")
        result = probe.metrics() | {"effects": probe.assert_effects()}
        if result["rss_growth_mb"] > profile.limits["max_rss_growth_mb"]:
            raise AssertionError(f"ROS RSS growth budget exceeded: {result}")
        return result


def replay(profile, directory, capture):
    from nebula_msgs.msg import NebulaPackets
    from rclpy.serialization import deserialize_message

    from .ros_probe import RosProbe

    expected = decode(profile, capture)
    with RosProbe(profile, directory, replay=True) as probe:
        probe.expected_hashes = expected
        # One subscription belongs to our packet recorder; require the decoder as well.
        probe.until(
            lambda: (
                probe.publisher.get_subscription_count() >= 2
                and probe.node.count_publishers(probe.namespace + "/seyond_points") > 0
            ),
            profile.limits["discovery_s"],
        )
        probe.spin(1)
        for data in records(capture, profile.capture_bytes):
            probe.publisher.publish(deserialize_message(data, NebulaPackets))
            probe.spin(0.1)
        probe.until(
            lambda: probe.counts.get("seyond_points", 0) >= len(expected),
            profile.limits["recovery_s"],
        )
        probe.spin(1)
        if probe.counts["seyond_points"] != len(expected):
            raise AssertionError("Replay produced extra clouds")
        return probe.metrics() | {"matched_clouds": len(expected)}


def disruption(profile, directory, *, down, up, expect, recovery=None, verify_config=False):
    """Stream, interrupt, confirm the expected symptom, restore, confirm recovery."""
    from .ros_probe import RosProbe, flag

    recovery = recovery or profile.limits["recovery_s"]

    with RosProbe(profile, directory) as probe:

        def streaming():
            return probe.counts.get("seyond_points", 0) >= profile.limits["min_clouds"]

        def locked(state):
            return flag(probe.diag, "ptp_locked") is state

        probe.until(streaming, profile.limits["discovery_s"])
        if expect == "ptp":
            probe.until(lambda: locked(True), profile.limits["recovery_s"])
        before = snapshot(profile)["config"] if verify_config else None
        try:
            down()
            probe.spin(1)  # Drain packets already in the NIC/DDS queues.
            count = probe.packet_count
            probe.spin(profile.limits["fault_s"])
            if expect == "silence":
                if probe.packet_count != count or probe.diag.get("level") != 3:
                    raise AssertionError(
                        "Disruption produced neither packet silence nor stale diagnostics"
                    )
            elif expect == "ptp":
                probe.until(lambda: locked(False), profile.limits["recovery_s"])
            else:
                probe.assert_stream()
        finally:
            up()
        probe.reset_measurement()
        probe.until(streaming, recovery)
        if expect == "ptp":
            probe.until(lambda: locked(True), profile.limits["recovery_s"])
        probe.reset_measurement()
        probe.spin(profile.limits["observe_s"])
        probe.assert_stream()
        result = probe.metrics() | {"effects": probe.assert_effects()}
        if before is not None:
            # A disruption that silently discards measurement settings is a failure,
            # even when the stream itself comes back.
            kept = {key: value for key, value in before.items() if key in SETTINGS}
            kept = {key: value for key, value in kept.items() if value is not None}
            assert_settings(snapshot(profile)["config"], kept)
            result["configuration_survived"] = sorted(kept)
        return result


def fault(profile, directory, name):
    hooks = profile.data["faults"][name]
    expect = {"link": "silence", "power": "silence", "ptp": "ptp"}.get(name, "stream")
    return disruption(
        profile,
        directory,
        down=lambda: run(
            hooks["down"], Path(directory) / "fault-down.log", profile.limits["command_s"]
        ),
        up=lambda: run(hooks["up"], Path(directory) / "fault-up.log", profile.limits["command_s"]),
        expect=expect,
    )


def op_doctor(profile, directory, request):
    """Prove the environment is usable without contacting the sensor."""
    import rclpy
    from ament_index_python.packages import get_package_prefix
    from nebula_py import SeyondDecoder

    cli(profile, directory, ["--help"])
    control_module(profile)
    if rclpy.ok():
        raise AssertionError("Doctor unexpectedly started with a ROS context")
    decoder = SeyondDecoder(profile.parameters)
    decoder.reset()
    if rclpy.ok():
        raise AssertionError("Offline decoder created a ROS context")
    return {
        "ready": True,
        "python": sys.executable,
        "package_prefixes": {
            name: get_package_prefix(name) for name in ("nebula_seyond", "nebula_py")
        },
        "hardware_contacted": False,
    }


def op_snapshot(profile, directory, request):
    return snapshot(profile)


def op_readback(profile, directory, request):
    cli(profile, directory, [])
    result = snapshot(profile)
    if not all(result["device"].get(k) for k in ("model", "serial_number", "fw_version")):
        raise AssertionError("Device identity/firmware readback incomplete")
    return result


def op_restore(profile, directory, request):
    settings = request.get("settings") or {}
    cli(profile, directory, setting_args(settings, profile.data["model"]))
    readback = snapshot(profile)
    assert_settings(readback["config"], settings)
    return observe(profile, directory, settings) | {"readback": readback}


def op_configure(profile, directory, request):
    settings = request.get("settings") or {}
    cli(profile, directory, setting_args(settings, profile.data["model"]))
    readback = snapshot(profile)
    assert_settings(readback["config"], settings)
    # Overrides carry what the driver needs to make the setting observable,
    # such as sensor-time stamping for a time_sync case. They are not settings.
    overrides = settings | (request.get("overrides") or {})
    return observe(profile, directory, overrides) | {"readback": readback}


def op_live(profile, directory, request):
    return observe(profile, directory, capture=True)


def op_receive(profile, directory, request):
    # An alternative receive path: multicast, sender-port filtering or sensor time.
    return observe(profile, directory, request.get("overrides") or {})


def op_observe(profile, directory, request):
    """late, soak, active and launch differ only in how one stream is observed."""
    operation = request["operation"]
    result = observe(
        profile,
        directory,
        late=operation == "late",
        active=operation == "active",
        launch=operation == "launch",
        duration=profile.limits["soak_s"] if operation == "soak" else None,
    )
    if operation == "active":
        readback = snapshot(profile)
        # Values the CLI leaves alone are not readback evidence of anything.
        expected = {
            key: value
            for key, value in profile.parameters.items()
            if key in SETTINGS
            and not (key == "frame_rate" and value == 0)
            and not (key.endswith("roi") and value == ROI_UNCHANGED)
        }
        assert_settings(readback["config"], expected)
        result["readback"] = readback
    return result


def op_restart(profile, directory, request):
    results = []
    for index in range(profile.limits["restart_cycles"]):
        child = Path(directory) / f"cycle-{index}"
        child.mkdir()
        results.append(observe(profile, child))
    return {"cycles": results}


def op_driver_recovery(profile, directory, request):
    from .ros_probe import RosProbe

    with RosProbe(profile, directory) as probe:
        probe.until(probe.publishing_all, profile.limits["discovery_s"])
        recovery = probe.recover()
        probe.spin(profile.limits["observe_s"])
        probe.assert_stream()
        return probe.metrics() | {"recovery": recovery, "effects": probe.assert_effects()}


def op_fault(profile, directory, request):
    return fault(profile, directory, request["fault"])


def op_stream_control(profile, directory, request):
    # Needs no managed switch or PDU: the sensor's own control plane stops the laser.
    return disruption(
        profile,
        directory,
        down=lambda: cli(profile, directory, ["--stop"]),
        up=lambda: cli(profile, directory, ["--start"]),
        expect="silence",
        verify_config=True,
    )


def op_reboot(profile, directory, request):
    # A successful control reply alone does not prove the sensor restarted.
    return disruption(
        profile,
        directory,
        down=lambda: cli(profile, directory, ["--reboot"]),
        up=lambda: None,
        expect="silence",
        recovery=profile.limits["reboot_s"],
        verify_config=True,
    )


def op_recover_fault(profile, directory, request):
    command = profile.data["faults"][request["fault"]]["up"]
    run(command, Path(directory) / "emergency-up.log", profile.limits["command_s"])
    return confirm_recovery(profile, directory, request)


def op_recover_stream(profile, directory, request):
    identity = snapshot(profile)
    if identity["device"].get("serial_number") != request["expected_serial"]:
        raise RuntimeError("Sensor identity unavailable or changed before emergency restart")
    cli(profile, directory, ["--start"])
    return confirm_recovery(profile, directory, request)


def confirm_recovery(profile, directory, request):
    """Observe the recovered stream, allowing a full recovery window for discovery."""
    recovery = Profile(
        profile.path,
        profile.data | {"limits": profile.limits | {"discovery_s": profile.limits["recovery_s"]}},
    )
    result = observe(recovery, directory)
    readback = snapshot(profile)
    assert_settings(readback["config"], request.get("expected_config", {}))
    return result | {"recovery_attempted": True, "readback": readback}


def op_offline(profile, directory, request):
    capture = request.get("capture")
    expected = decode(profile, capture)
    for size in (1, 7, 128):
        for cdr in (False, True):
            if decode(profile, capture, batch_size=size, serialized=cdr) != expected:
                raise AssertionError(f"Offline partition mismatch: batch={size}, CDR={cdr}")
    return {"matched_clouds": len(expected), "partitions": 6}


def op_replay(profile, directory, request):
    return replay(profile, directory, request.get("capture"))


def op_clock_replay(profile, directory, request):
    settings = request.get("settings") or {}
    clock_profile = Profile(
        profile.path, profile.data | {"parameters": profile.parameters | settings}
    )
    return replay(clock_profile, directory, request.get("capture"))


def op_download(profile, directory, request):
    directory = Path(directory)
    cli(profile, directory, ["--download"])
    found = {}
    for name in ("anglehv_table.bin", "geo_calibration.yaml", "sn_calibration.yaml"):
        path = directory / name
        if path.is_file() and path.stat().st_size > 0:
            found[name] = path.stat().st_size
    if not found:
        raise AssertionError("CLI exited but no nonempty calibration file was downloaded")
    angle = directory / "anglehv_table.bin"
    if not angle.exists():
        if profile.data["model"] == "HummingbirdD1":
            raise AssertionError("Compact Hummingbird requires a downloaded angle table")
        return {"downloaded_bytes": found, "angle_table_consumed": False}
    # Imported only once a table exists, so a download that produced nothing
    # still reports that plainly in an environment without the ROS packages.
    from nebula_msgs.msg import NebulaPackets
    from nebula_py import SeyondDecoder
    from rclpy.serialization import deserialize_message

    decoder = SeyondDecoder(profile.parameters | {"calibration_file": str(angle)})
    clouds = 0
    for data in records(request.get("capture"), profile.capture_bytes):
        result = decoder.decode(deserialize_message(data, NebulaPackets))
        if result.errors:
            raise AssertionError("Downloaded calibration rejected recorded packets")
        clouds += len(result)
    if clouds < profile.limits["min_clouds"]:
        raise AssertionError("Downloaded angle table did not decode complete captured frames")
    return {"downloaded_bytes": found, "angle_table_consumed": True}


#: Every operation the runner may request, as named in catalog.Case.operation.
OPERATIONS = {
    "doctor": op_doctor,
    "snapshot": op_snapshot,
    "readback": op_readback,
    "restore": op_restore,
    "configure": op_configure,
    "live": op_live,
    "receive": op_receive,
    "late": op_observe,
    "soak": op_observe,
    "active": op_observe,
    "launch": op_observe,
    "restart": op_restart,
    "driver_recovery": op_driver_recovery,
    "fault": op_fault,
    "stream_control": op_stream_control,
    "reboot": op_reboot,
    "recover_fault": op_recover_fault,
    "recover_stream": op_recover_stream,
    "offline": op_offline,
    "replay": op_replay,
    "clock_replay": op_clock_replay,
    "download": op_download,
}


def execute(profile, directory, request):
    operation = request["operation"]
    if operation not in OPERATIONS:
        raise ValueError(f"Unknown worker operation: {operation}")
    return OPERATIONS[operation](profile, directory, request)


def interrupted(signum, frame):
    raise KeyboardInterrupt(signal.Signals(signum).name)


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("profile")
    parser.add_argument("directory")
    parser.add_argument("request")
    args = parser.parse_args(argv)
    # The driver and every command run in their own sessions, beyond the runner's
    # group signal. Both signals must unwind through each `finally` so those
    # sessions are stopped and fault hooks restored, instead of being orphaned.
    previous = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM)}
    for sig in previous:
        signal.signal(sig, interrupted)
    try:
        profile = Profile.load(args.profile)
        result = execute(profile, args.directory, json.loads(Path(args.request).read_text()))
        (Path(args.directory) / "result.json").write_text(json.dumps(result, indent=2) + "\n")
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)


if __name__ == "__main__":
    main()
