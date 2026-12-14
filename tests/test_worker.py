import pytest

from nebula_hil import worker


def test_cli_real_argv_no_shell(make_profile, tmp_path, monkeypatch):
    calls = []
    monkeypatch.setattr(worker, "run", lambda *a, **k: calls.append((a, k)))
    profile = make_profile()
    worker.cli(profile, tmp_path, ["--return-mode", "Dual"])
    argv = calls[0][0][0]
    assert argv[-2:] == ["--return-mode", "Dual"]
    assert argv[0] == "/usr/bin/python3"
    # The profile states the model, so the CLI enforces that model's limits
    # instead of guessing from the single letter get_model answers with.
    assert argv[argv.index("--sensor-model") + 1] == profile.data["model"]
    assert "shell" not in calls[0][1]


@pytest.mark.parametrize("operation", ["configure", "restore"])
def test_configuration_verified_before_stream(make_profile, tmp_path, monkeypatch, operation):
    calls = []
    monkeypatch.setattr(worker, "cli", lambda *a: calls.append("cli"))
    monkeypatch.setattr(worker, "snapshot", lambda p: {"config": {"return_mode": "Dual"}})
    monkeypatch.setattr(worker, "observe", lambda *a, **k: calls.append("ros") or {"clouds": 3})
    result = worker.execute(
        make_profile(), tmp_path, {"operation": operation, "settings": {"return_mode": "Dual"}}
    )
    assert result["clouds"] == 3
    assert calls == ["cli", "ros"]


def test_configuration_rejection_never_observes(make_profile, tmp_path, monkeypatch):
    monkeypatch.setattr(worker, "cli", lambda *a: None)
    monkeypatch.setattr(worker, "snapshot", lambda p: {"config": {"return_mode": "Single"}})
    monkeypatch.setattr(worker, "observe", lambda *a, **k: pytest.fail("Readback must match first"))
    with pytest.raises(AssertionError):
        worker.execute(
            make_profile(),
            tmp_path,
            {"operation": "configure", "settings": {"return_mode": "Dual"}},
        )


def test_readback_checks_identity(make_profile, tmp_path, monkeypatch):
    monkeypatch.setattr(worker, "cli", lambda *a: None)
    monkeypatch.setattr(worker, "snapshot", lambda p: {"device": {"model": "FalconK"}})
    with pytest.raises(AssertionError, match="incomplete"):
        worker.execute(make_profile(), tmp_path, {"operation": "readback"})


def test_restart_cycles(make_profile, tmp_path, monkeypatch):
    monkeypatch.setattr(worker, "observe", lambda *a, **k: {"clouds": 3})
    result = worker.execute(make_profile(), tmp_path, {"operation": "restart"})
    assert len(result["cycles"]) == 5


def test_download_exit_code_not_sufficient(make_profile, tmp_path, monkeypatch):
    monkeypatch.setattr(worker, "cli", lambda *a: None)
    with pytest.raises(AssertionError, match="no nonempty"):
        worker.execute(make_profile(), tmp_path, {"operation": "download"})


def test_offline_compares_every_partition(make_profile, tmp_path, monkeypatch):
    calls = []

    def decode(*a, **options):
        calls.append(options)
        return ["hash"]

    monkeypatch.setattr(worker, "decode", decode)
    result = worker.execute(make_profile(), tmp_path, {"operation": "offline", "capture": "file"})
    assert len(calls) == 7 and result["partitions"] == 6


def test_offline_mismatch_detected(make_profile, tmp_path, monkeypatch):
    monkeypatch.setattr(worker, "decode", lambda *a, **k: [k.get("batch_size", 99)])
    with pytest.raises(AssertionError, match="mismatch"):
        worker.execute(make_profile(), tmp_path, {"operation": "offline", "capture": "file"})


def test_bad_operation(make_profile, tmp_path):
    with pytest.raises(ValueError):
        worker.execute(make_profile(), tmp_path, {"operation": "not-a-real-operation"})


def test_fault_up_runs_if_down_fails(make_profile, profile_data, tmp_path, monkeypatch):
    from nebula_hil import ros_probe

    profile_data["faults"] = {"link": {"down": ["/bin/false"], "up": ["/bin/true"]}}

    class FakeProbe:
        counts = {"seyond_points": 10}

        def __init__(self, *args, **kwargs):
            pass

        def __enter__(self):
            return self

        def __exit__(self, *args):
            pass

        def until(self, predicate, timeout):
            assert predicate()

    calls = []

    def run(argv, *args, **kwargs):
        calls.append(argv)
        if argv == ["/bin/false"]:
            raise RuntimeError("Injected down-command failure")

    monkeypatch.setattr(ros_probe, "RosProbe", FakeProbe)
    monkeypatch.setattr(worker, "run", run)
    with pytest.raises(RuntimeError, match="Injected"):
        worker.fault(make_profile(profile_data), tmp_path, "link")
    assert calls == [["/bin/false"], ["/bin/true"]]


@pytest.mark.parametrize("serial", ["SERIAL", "WRONG", None])
def test_emergency_stream_recovery_checks_identity_before_writing(
    make_profile, tmp_path, monkeypatch, serial
):
    writes = []
    monkeypatch.setattr(
        worker,
        "snapshot",
        lambda p: {"device": {"serial_number": serial}, "config": {"return_mode": "Single"}},
    )
    monkeypatch.setattr(worker, "cli", lambda p, d, args: writes.append(args))
    monkeypatch.setattr(worker, "observe", lambda *args, **kwargs: {"healthy": True})
    request = dict(
        operation="recover_stream",
        expected_serial="SERIAL",
        expected_config={"return_mode": "Single"},
    )
    if serial == "SERIAL":
        assert worker.execute(make_profile(), tmp_path, request)["recovery_attempted"]
        assert writes == [["--start"]]
    else:
        with pytest.raises(RuntimeError, match="identity"):
            worker.execute(make_profile(), tmp_path, request)
        assert writes == []


def test_emergency_recovery_checks_readback(make_profile, profile_data, tmp_path, monkeypatch):
    profile_data["faults"] = {"link": {"down": ["/bin/true"], "up": ["/bin/true"]}}
    monkeypatch.setattr(worker, "run", lambda *a, **k: None)
    monkeypatch.setattr(worker, "observe", lambda *a, **k: {"clouds": 10})
    monkeypatch.setattr(worker, "snapshot", lambda p: {"config": {"return_mode": "Single"}})
    with pytest.raises(AssertionError):
        worker.execute(
            make_profile(profile_data),
            tmp_path,
            {
                "operation": "recover_fault",
                "fault": "link",
                "expected_config": {"return_mode": "Dual"},
            },
        )


def test_receive_variant_passes_parameter_overrides(make_profile, tmp_path, monkeypatch):
    seen = []
    monkeypatch.setattr(worker, "observe", lambda p, d, params: seen.append(params) or {"ok": 1})
    result = worker.execute(
        make_profile(),
        tmp_path,
        {"operation": "receive", "overrides": {"multicast_ip": "239.192.0.10"}},
    )
    assert result == {"ok": 1} and seen == [{"multicast_ip": "239.192.0.10"}]


def test_receive_variant_without_overrides_is_plain_observation(
    make_profile, tmp_path, monkeypatch
):
    seen = []
    monkeypatch.setattr(worker, "observe", lambda p, d, params: seen.append(params) or {})
    worker.execute(make_profile(), tmp_path, {"operation": "receive"})
    assert seen == [{}]


def fake_probe(monkeypatch, **state):
    from nebula_hil import ros_probe

    class FakeProbe:
        def __init__(self, *args, **kwargs):
            self.counts = {"seyond_points": 10}
            self.packet_count = state.get("packets", 0)
            self.diag = {"level": state.get("level", 3)}

        def __enter__(self):
            return self

        def __exit__(self, *args):
            pass

        def until(self, predicate, timeout):
            assert predicate()

        def spin(self, seconds):
            pass

        def reset_measurement(self):
            pass

        def assert_stream(self):
            pass

        def assert_effects(self):
            return {"proven": {}, "unproven": {}}

        def metrics(self):
            return {"counts": self.counts}

    monkeypatch.setattr(ros_probe, "RosProbe", FakeProbe)


@pytest.mark.parametrize(
    "operation,expected",
    [("stream_control", [["--stop"], ["--start"]]), ("reboot", [["--reboot"]])],
)
def test_control_plane_recovery_uses_the_real_cli(
    make_profile, tmp_path, monkeypatch, operation, expected
):
    fake_probe(monkeypatch)
    calls = []
    monkeypatch.setattr(worker, "cli", lambda p, d, args: calls.append(args))
    monkeypatch.setattr(worker, "snapshot", lambda p: {"config": {"return_mode": "Single"}})
    result = worker.execute(make_profile(), tmp_path, {"operation": operation})
    assert calls == expected
    assert result["configuration_survived"] == ["return_mode"]


def test_reboot_that_loses_configuration_fails(make_profile, tmp_path, monkeypatch):
    fake_probe(monkeypatch)
    monkeypatch.setattr(worker, "cli", lambda p, d, args: None)
    readings = iter([{"config": {"return_mode": "Dual"}}, {"config": {"return_mode": "Single"}}])
    monkeypatch.setattr(worker, "snapshot", lambda p: next(readings))
    with pytest.raises(AssertionError, match="return_mode"):
        worker.execute(make_profile(), tmp_path, {"operation": "reboot"})


def test_stream_stop_without_silence_fails(make_profile, tmp_path, monkeypatch):
    fake_probe(monkeypatch, level=0)
    monkeypatch.setattr(worker, "cli", lambda p, d, args: None)
    monkeypatch.setattr(worker, "snapshot", lambda p: {"config": {}})
    with pytest.raises(AssertionError, match="silence"):
        worker.execute(make_profile(), tmp_path, {"operation": "stream_control"})


def test_control_plane_recovery_restarts_streaming_even_when_stop_fails(
    make_profile, tmp_path, monkeypatch
):
    fake_probe(monkeypatch)
    calls = []

    def cli(profile, directory, args):
        calls.append(args)
        if args == ["--stop"]:
            raise RuntimeError("Injected stop failure")

    monkeypatch.setattr(worker, "cli", cli)
    monkeypatch.setattr(worker, "snapshot", lambda p: {"config": {}})
    with pytest.raises(RuntimeError, match="Injected"):
        worker.execute(make_profile(), tmp_path, {"operation": "stream_control"})
    assert calls == [["--stop"], ["--start"]]


def test_configuration_case_observes_with_the_setting_and_its_override(
    make_profile, tmp_path, monkeypatch
):
    """A time_sync case must reach the stream with sensor stamping switched on."""
    seen = []
    monkeypatch.setattr(worker, "cli", lambda *args: None)
    monkeypatch.setattr(worker, "snapshot", lambda profile: {"config": {"time_sync": "PTP"}})
    monkeypatch.setattr(worker, "observe", lambda p, d, params: seen.append(params) or {})
    worker.execute(
        make_profile(),
        tmp_path,
        {
            "operation": "configure",
            "settings": {"time_sync": "PTP"},
            "overrides": {"use_sensor_time": True},
        },
    )
    assert seen == [{"time_sync": "PTP", "use_sensor_time": True}]


def test_configuration_case_without_an_override_observes_the_setting_alone(
    make_profile, tmp_path, monkeypatch
):
    seen = []
    monkeypatch.setattr(worker, "cli", lambda *args: None)
    monkeypatch.setattr(worker, "snapshot", lambda profile: {"config": {"return_mode": "Dual"}})
    monkeypatch.setattr(worker, "observe", lambda p, d, params: seen.append(params) or {})
    worker.execute(
        make_profile(), tmp_path, {"operation": "configure", "settings": {"return_mode": "Dual"}}
    )
    assert seen == [{"return_mode": "Dual"}]


@pytest.mark.parametrize("name", ["SIGTERM", "SIGINT"])
def test_worker_signal_unwinds_through_cleanup(make_profile, tmp_path, monkeypatch, name):
    """A terminated worker must still run each finally, or its driver is orphaned."""
    import os
    import signal
    import time

    sig = getattr(signal, name)
    profile = make_profile()
    request = tmp_path / "request.json"
    request.write_text('{"operation": "live"}')
    cleaned = []

    def live(*args):
        try:
            os.kill(os.getpid(), sig)
            time.sleep(5)
        finally:
            cleaned.append(True)

    monkeypatch.setitem(worker.OPERATIONS, "live", live)
    before = signal.getsignal(sig)
    with pytest.raises(KeyboardInterrupt, match=name):
        worker.main([str(profile.path), str(tmp_path), str(request)])
    assert cleaned == [True]
    assert signal.getsignal(sig) is before
