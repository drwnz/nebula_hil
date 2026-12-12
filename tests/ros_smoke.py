"""Explicit synthetic ROS smoke test. Never contacts a physical sensor.

Run after sourcing the Seyond stack, with --fixtures-dir pointing at nebula_py's
BUILD_TESTING build directory. Not collected by the ordinary unit-test suite.
"""

import argparse
import importlib.util
import json
import socket
import sys
import tempfile
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from nebula_hil.capture import Capture
from nebula_hil.profile import Profile
from nebula_hil.ros_probe import RosProbe
from nebula_hil.worker import decode, replay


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
        for model in ("FalconK", "RobinW", "RobinE1X", "HummingbirdD1"):
            directory = root / model
            directory.mkdir()
            data = yaml.safe_load((base / f"profiles/{model}.example.yaml").read_text())
            data["parameters"].update(sensor_ip="127.0.0.1", host_ip="127.0.0.1")
            if model == "HummingbirdD1":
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


if __name__ == "__main__":
    main()
