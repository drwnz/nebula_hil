"""Explicit synthetic ROS smoke test. Never contacts a physical sensor.

Run after sourcing the Seyond stack, with --fixtures-dir pointing at nebula_py's
BUILD_TESTING build directory. Not collected by the ordinary unit-test suite.
"""

import argparse
import importlib.util
import json
import math
import socket
import struct
import sys
import tempfile
import threading
from pathlib import Path
from types import SimpleNamespace

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from nebula_hil.capture import Capture
from nebula_hil.profile import Profile
from nebula_hil.ros_probe import RosProbe
from nebula_hil.worker import decode, observe, replay


def simulator_contract(root, base):
    """Decode independently generated wire data with the real C++ implementation."""
    from nebula_msgs.msg import NebulaPacket
    from nebula_py import SeyondDecoder

    spec = importlib.util.spec_from_file_location("seyond_sim", base / "simulator/seyond_sim.py")
    sim = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(sim)
    layouts = [
        ("FalconK", "sphere"),
        ("RobinW", "sphere"),
        ("RobinW", "compact"),
        ("RobinE1X", "compact"),
        ("HummingbirdD1", "compact"),
    ]
    for model, layout in layouts:
        for mode, name in ((1, "Single"), (2, "Dual"), (3, "StrongestFurthest")):
            sensor = sim.State(
                SimpleNamespace(
                    model=model,
                    layout=layout,
                    fault=[],
                    require_start=False,
                    serial="SIM0123456789",
                    host_ip="127.0.0.1",
                    sensor_ip="127.0.0.1",
                    log_commands=False,
                    rate=10.0,
                )
            )
            sensor.set("return_mode", str(mode))
            parameters = {"sensor_model": model, "frame_id": "simulator", "return_mode": name}
            if layout == "compact":
                path = root / f"{model}-anglehv.bin"
                path.write_bytes(sensor.anglehv_table())
                parameters["calibration_file"] = str(path)
            decoder = SeyondDecoder(parameters)
            payload = sim.build_frame(sensor, 1, blocks_per_packet=1, packets_per_frame=1)[0]
            packet = NebulaPacket(data=payload)
            packet.stamp.sec = 200
            result = decoder.decode(packet)
            assert not result.errors, (model, layout, name, result.errors)
            assert len(result) == 1, (model, layout, name)
            cloud = result.results[0].pointcloud
            assert cloud.width * cloud.height == (8 if layout == "compact" else 4) * (
                1 if mode == 1 else 2
            )
            fields = {field.name: field.offset for field in cloud.fields}
            for index in range(cloud.width * cloud.height):
                for axis in ("x", "y", "z"):
                    assert math.isfinite(
                        struct.unpack_from(
                            "<f", cloud.data, index * cloud.point_step + fields[axis]
                        )[0]
                    )
    print(json.dumps({"simulator_native_contracts": 18}), flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--fixtures-dir", required=True)
    args = parser.parse_args()
    fixture_path = next(Path(args.fixtures_dir).glob("_seyond_fixtures*.so"))
    spec = importlib.util.spec_from_file_location("_seyond_fixtures", fixture_path)
    fixtures = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(fixtures)
    from nebula_msgs.msg import NebulaPacket, NebulaPackets
    from rclpy.serialization import serialize_message

    base = Path(__file__).resolve().parents[1]
    with tempfile.TemporaryDirectory(prefix="nebula-hil-smoke-") as temporary:
        root = Path(temporary)
        simulator_contract(root, base)
        for model in ("FalconK", "RobinW", "RobinE1X", "HummingbirdD1"):
            directory = root / model
            directory.mkdir()
            data = yaml.safe_load((base / f"profiles/{model}.example.yaml").read_text())
            data["parameters"].update(sensor_ip="127.0.0.1", host_ip="127.0.0.1")
            # Compact-only models need an angle table; a zeroed Hummingbird-sized table also
            # covers the Robin E1X's smaller 12-set one.
            if model in ("RobinE1X", "HummingbirdD1"):
                calibration = directory / "synthetic-table.bin"
                calibration.write_bytes(bytes(10 + 192 * 256 * 4))
                data["parameters"]["calibration_file"] = str(calibration)
            path = directory / "profile.yaml"
            path.write_text(yaml.safe_dump(data))
            profile = Profile.load(path)
            payloads = fixtures.packets(model)
            capture = directory / "packets.cdr"
            writer = Capture(capture, 1024**2)
            for index, payload in enumerate(payloads):
                packet = NebulaPacket(data=payload)
                packet.stamp.sec = 200 + index
                writer.add(serialize_message(NebulaPackets(packets=[packet])))
            writer.close()
            expected = decode(profile, capture)
            assert len(expected) == 3
            assert decode(profile, capture, batch_size=7, serialized=True) == expected
            result = replay(profile, directory, capture)
            assert result["matched_clouds"] == 3
            clock_directory = directory / "sensor-time"
            clock_directory.mkdir()
            clock_profile = Profile(
                path, data | {"parameters": profile.parameters | {"use_sensor_time": True}}
            )
            assert decode(clock_profile, capture) != expected
            assert replay(clock_profile, clock_directory, capture)["matched_clouds"] == 3
            print(json.dumps({"model": model, "replay": "passed", "matched_clouds": 3}), flush=True)
        # Exercise the actual shipped XML launch route and live UDP observer too.
        directory = root / "launch"
        directory.mkdir()
        data = yaml.safe_load((base / "profiles/FalconK.example.yaml").read_text())
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as reservation:
            reservation.bind(("127.0.0.1", 0))
            port = reservation.getsockname()[1]
        data["parameters"].update(sensor_ip="127.0.0.1", host_ip="127.0.0.1", udp_port=port)
        path = directory / "profile.yaml"
        path.write_text(yaml.safe_dump(data))
        with RosProbe(Profile.load(path), directory, launch=True, capture=True) as probe:
            probe.until(
                lambda: probe.node.count_publishers(probe.namespace + "/seyond_points") > 0, 20
            )
            probe.spin(2)
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
                for _ in range(5):
                    for payload in fixtures.packets("FalconK"):
                        sender.sendto(payload, ("127.0.0.1", port))
                        probe.spin(0.2)
            probe.assert_stream()
            effects = probe.assert_effects()
            print(
                json.dumps(
                    {"launch_udp": "passed", "metrics": probe.metrics(), "effects": effects}
                ),
                flush=True,
            )
        # The production worker observer, rather than only the lower-level probe.
        directory = root / "observe"
        directory.mkdir()
        stop = threading.Event()

        def emit():
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
                while not stop.is_set():
                    for payload in fixtures.packets("FalconK"):
                        sender.sendto(payload, ("127.0.0.1", port))
                        stop.wait(0.05)

        thread = threading.Thread(target=emit)
        thread.start()
        try:
            result = observe(Profile.load(path), directory, duration=1.5, capture=True)
            assert all(
                result["counts"].get(topic, 0) >= 3
                for topic in ("seyond_points", "aw_points", "aw_points_ex")
            )
            assert result["capture_records"] > 0
            print(json.dumps({"worker_observe": "passed", "metrics": result}), flush=True)
            recovery_dir = root / "recover"
            recovery_dir.mkdir()
            with RosProbe(Profile.load(path), recovery_dir) as probe:
                probe.until(lambda: probe.counts.get("seyond_points", 0) >= 3, 20)
                recovery = probe.recover()
                probe.spin(1)
                probe.assert_stream()
                print(json.dumps({"same_process_recovery": recovery}), flush=True)
        finally:
            stop.set()
            thread.join(timeout=2)
            assert not thread.is_alive()


if __name__ == "__main__":
    main()
