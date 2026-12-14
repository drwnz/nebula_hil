"""Real rclpy observation and replay; imported only in a sourced ROS environment."""

import signal
import subprocess
import threading
import time
import uuid
import xml.etree.ElementTree as ET
from collections import deque
from pathlib import Path

import yaml

from .capture import Capture
from .clouds import combine, digest, measure, validate
from .process import STOP_S

#: How long close() waits for the driver log to drain after the driver stops.
LOG_DRAIN_S = 3
#: Longest close() spends on the driver: a full stop plus draining its log.
CLOSE_S = STOP_S + LOG_DRAIN_S

#: Each published topic carries its own field layout and angle contract:
#: seyond_points publishes the native radian contract, while aw_points_ex
#: deliberately republishes azimuth in centidegrees.
TOPIC_LAYOUTS = {"seyond_points": "native", "aw_points": "basic", "aw_points_ex": "extended"}


def flag(diagnostics, key):
    """Diagnostic booleans reach us as True/False or 1/0 depending on the publisher."""
    value = str(diagnostics.get(key, "")).strip().lower()
    if value in ("true", "1"):
        return True
    if value in ("false", "0"):
        return False
    return None


class RosProbe:
    def __init__(
        self,
        profile,
        directory,
        parameters=None,
        *,
        replay=False,
        capture=False,
        clouds=True,
        launch=False,
    ):
        import rclpy
        from diagnostic_msgs.msg import DiagnosticArray
        from nebula_msgs.msg import NebulaPackets
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data

        self.directory = Path(directory)
        self.profile = profile
        self.launch = launch
        self.params = profile.parameters | (parameters or {})
        self.params.update(launch_hw=not replay)
        self.namespace = "/hil_" + uuid.uuid4().hex[:12]
        self.context = Context()
        rclpy.init(context=self.context)
        self.node = rclpy.create_node("observer", namespace=self.namespace, context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.cloud_subs = []
        self.counts = {}
        self.first = {}
        self.last = {}
        self.max_gap = {}
        self.last_stamp = {}
        self.hashes = []
        self.expected_hashes = None
        self.diag = {}
        self.diag_seen = set()
        self.effect = {}
        self.max_skew_s = 0.0
        self.packet_count = 0
        self.packet_records = 0
        self.errors = []
        self.rss_samples = deque(maxlen=600)
        self.rss_first = None
        self.rss_peak = 0
        self.process = None
        self.log_thread = None
        self.capture = (
            Capture(self.directory / "packets.cdr", profile.capture_bytes) if capture else None
        )
        self.packet_sub = self.node.create_subscription(
            NebulaPackets,
            self.namespace + "/seyond_packets",
            self._packets,
            qos_profile_sensor_data,
        )
        self.diag_sub = self.node.create_subscription(
            DiagnosticArray, "/diagnostics", self._diagnostics, 10
        )
        self.publisher = (
            self.node.create_publisher(
                NebulaPackets, self.namespace + "/seyond_packets", qos_profile_sensor_data
            )
            if replay
            else None
        )
        if clouds:
            self.subscribe_clouds()

    def subscribe_clouds(self):
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import PointCloud2

        for name in TOPIC_LAYOUTS:
            self.cloud_subs.append(
                self.node.create_subscription(
                    PointCloud2,
                    self.namespace + "/" + name,
                    lambda message, topic=name: self._cloud(topic, message),
                    qos_profile_sensor_data,
                )
            )

    def _cloud(self, topic, message):
        try:
            stamp = validate(
                message,
                self.params["frame_id"],
                ranges=self.profile.ranges,
                layout=TOPIC_LAYOUTS[topic],
            )
            now = time.monotonic()
            self.first.setdefault(topic, now)
            if topic in self.last:
                self.max_gap[topic] = max(self.max_gap.get(topic, 0), now - self.last[topic])
                if stamp < self.last_stamp[topic]:
                    raise AssertionError(f"{topic} timestamp went backwards")
            self.last[topic] = now
            self.last_stamp[topic] = stamp
            self.counts[topic] = self.counts.get(topic, 0) + 1
            if topic == "seyond_points":
                combine(self.effect, measure(message))
                # Stamps are epoch nanoseconds, so wall time is the only comparison.
                self.max_skew_s = max(self.max_skew_s, abs(time.time() - stamp / 1e9))
                if self.expected_hashes is not None:
                    index = self.counts[topic] - 1
                    if (
                        index >= len(self.expected_hashes)
                        or digest(message) != self.expected_hashes[index]
                    ):
                        raise AssertionError(f"ROS/Python replay differs at cloud {index}")
                elif len(self.hashes) < 32:
                    self.hashes.append(digest(message))
        except Exception as error:
            self.errors.append(str(error))

    def _packets(self, message):
        self.packet_count += len(message.packets)
        self.packet_records += 1
        if self.capture:
            from rclpy.serialization import serialize_message

            self.capture.add(serialize_message(message))

    def _diagnostics(self, message):
        for status in message.status:
            if self.namespace not in status.name:
                continue
            if not status.name.endswith("seyond_packets"):
                continue
            self.diag = {item.key: item.value for item in status.values}
            level = status.level[0] if isinstance(status.level, bytes) else int(status.level)
            self.diag.update(level=level, message=status.message)
            self.diag_seen.add(level)

    def _drain_log(self):
        written = 0
        with (self.directory / "driver.log").open("wb") as output:
            while chunk := self.process.stdout.read1(8192):
                remaining = max(0, 10 * 1024**2 - written)
                output.write(chunk[:remaining])
                written += len(chunk[:remaining])

    def start(self):
        from ament_index_python.packages import get_package_prefix

        parameter_file = self.directory / "parameters.yaml"
        parameter_file.write_text(yaml.safe_dump({"/**": {"ros__parameters": self.params}}))
        executable = (
            Path(get_package_prefix("nebula_seyond")) / "lib/nebula_seyond/seyond_ros_wrapper_node"
        )
        command = [
            str(executable),
            "--ros-args",
            "--params-file",
            str(parameter_file),
            "-r",
            "__ns:=" + self.namespace,
        ]
        if self.launch:
            root = ET.Element("launch")
            group = ET.SubElement(root, "group")
            ET.SubElement(group, "push-ros-namespace", namespace=self.namespace)
            include = ET.SubElement(
                group,
                "include",
                file="$(find-pkg-share nebula_seyond)/launch/seyond_launch_all_hw.xml",
            )
            arguments = {
                key: self.params[key]
                for key in (
                    "sensor_model",
                    "sensor_ip",
                    "host_ip",
                    "udp_port",
                    "setup_sensor",
                    "launch_hw",
                )
            }
            arguments.update(
                config_file=str(parameter_file),
                calibration_file=self.params.get("calibration_file", ""),
            )
            for key, value in arguments.items():
                ET.SubElement(
                    include,
                    "arg",
                    name=key,
                    value=str(value).lower() if isinstance(value, bool) else str(value),
                )
            wrapper = self.directory / "acceptance.launch.xml"
            ET.ElementTree(root).write(wrapper, encoding="unicode")
            command = ["ros2", "launch", str(wrapper)]
        # Its own session, so a `ros2 launch` parent that ignores SIGINT cannot leave
        # the node orphaned, still holding the sensor's UDP port for the next case.
        self.process = subprocess.Popen(
            command,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            stdin=subprocess.DEVNULL,
            start_new_session=True,
        )
        self.log_thread = threading.Thread(target=self._drain_log, daemon=True)
        self.log_thread.start()
        return self

    def spin(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if self.process.poll() is not None:
                raise RuntimeError(f"ROS process exited {self.process.returncode}; see driver.log")
            self.executor.spin_once(timeout_sec=min(0.05, max(0, deadline - time.monotonic())))
            if self.errors:
                raise AssertionError(self.errors[0])
            self._rss()

    def until(self, predicate, timeout):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                raise AssertionError("ROS acceptance deadline exceeded")
            self.spin(min(0.1, deadline - time.monotonic()))

    def recover(self):
        """Exercise the same-process receiver recovery, never a physical reboot."""
        from std_srvs.srv import Trigger

        client = self.node.create_client(Trigger, self.namespace + "/seyond_ros_wrapper/recover")
        pid = self.process.pid
        try:
            self.until(client.service_is_ready, self.profile.limits["discovery_s"])
            future = client.call_async(Trigger.Request())
            self.until(future.done, self.profile.limits["recovery_s"])
            response = future.result()
            if not response.success:
                raise AssertionError(f"Driver recovery failed: {response.message}")
            if self.process.pid != pid or self.process.poll() is not None:
                raise AssertionError("Driver recovery replaced or lost the ROS process")
            # Only post-service clouds count as evidence that publication resumed.
            self.reset_measurement()
            self.until(self.publishing_all, self.profile.limits["recovery_s"])
            return {"pid": pid, "message": response.message}
        finally:
            self.node.destroy_client(client)

    def _rss(self):
        # ros2 run is a Python parent. Include its executable descendants, not only the CLI.
        if self.rss_samples and time.monotonic() - self.rss_samples[-1][0] < 1:
            return
        pending, total = [self.process.pid], 0
        while pending:
            pid = pending.pop()
            try:
                status = Path(f"/proc/{pid}/status").read_text()
                total += next(
                    int(line.split()[1])
                    for line in status.splitlines()
                    if line.startswith("VmRSS:")
                )
                children = Path(f"/proc/{pid}/task/{pid}/children").read_text()
                pending.extend(int(child) for child in children.split())
            except (OSError, StopIteration):
                continue
        mb = total / 1024
        self.rss_first = mb if self.rss_first is None else self.rss_first
        self.rss_peak = max(self.rss_peak, mb)
        self.rss_samples.append((time.monotonic(), mb))
        if mb > self.profile.limits["max_rss_mb"]:
            raise AssertionError("ROS process tree exceeded RSS budget")

    def assert_stream(self, *, diagnostics=True):
        for topic in TOPIC_LAYOUTS:
            count = self.counts.get(topic, 0)
            if count < self.profile.limits["min_clouds"]:
                raise AssertionError(f"Insufficient {topic} clouds: {count}")
            interval = self.last[topic] - self.first[topic]
            if interval <= 0 or (count - 1) / interval < self.profile.limits["min_rate_hz"]:
                raise AssertionError(f"{topic} rate below acceptance budget")
            if self.max_gap.get(topic, 0) > self.profile.limits["max_gap_s"]:
                raise AssertionError(f"{topic} exceeded maximum inter-cloud gap")
            if time.monotonic() - self.last[topic] > self.profile.limits["max_gap_s"]:
                raise AssertionError(f"{topic} stopped before the end of observation")
        if self.packet_count == 0:
            raise AssertionError("No recorded packets")
        if diagnostics:
            for key in (
                "packets",
                "invalid_packets",
                "unsupported_packets",
                "missing_calibration_packets",
                "discarded_scans",
                "sequence_gap_estimate",
            ):
                if key not in self.diag:
                    raise AssertionError(f"Missing packet diagnostic: {key}")
                if key not in ("packets", "sequence_gap_estimate") and int(self.diag[key]) != 0:
                    raise AssertionError(f"Nonzero {key}: {self.diag[key]}")
            # Lost packets are a budget rather than a hard zero: a lab network may
            # drop one legitimately, but the allowance has to be declared, not assumed.
            gaps = int(self.diag["sequence_gap_estimate"])
            if gaps > self.profile.limits["max_sequence_gaps"]:
                raise AssertionError(f"Estimated sequence gaps exceeded the budget: {gaps}")
            if self.diag["level"] > 1:
                raise AssertionError(f"Unhealthy packet diagnostic: {self.diag}")
            self.assert_receive_path()

    def assert_receive_path(self):
        """The driver reports where it is actually listening; acceptance must check it."""
        if not self.params.get("launch_hw"):
            return
        for key in (
            "passive_udp",
            "receive_destination_ip",
            "destination_from_sensor",
            "control_plane",
        ):
            if key not in self.diag:
                raise AssertionError(f"Missing receive diagnostic: {key}")
        active = bool(self.params.get("setup_sensor"))
        if flag(self.diag, "passive_udp") != (not active):
            raise AssertionError(
                f"passive_udp={self.diag['passive_udp']!r} contradicts setup_sensor={active}"
            )
        group = self.params.get("multicast_ip") or ""
        reported = self.diag["receive_destination_ip"]
        if group:
            if reported != group:
                raise AssertionError(f"Receiving on {reported!r}, not the group {group!r}")
        elif not active:
            if reported != self.params["host_ip"]:
                raise AssertionError(
                    f"Receiving on {reported!r}, not the host {self.params['host_ip']!r}"
                )
        elif flag(self.diag, "destination_from_sensor") is not True:
            raise AssertionError(
                "Active setup did not confirm the receive endpoint with the sensor: "
                f"{self.diag['control_plane']!r}"
            )

    def publishing_all(self):
        """True once every published cloud topic has produced at least one cloud."""
        return all(self.counts.get(topic, 0) > 0 for topic in TOPIC_LAYOUTS)

    def rate(self, topic):
        count = self.counts.get(topic, 0)
        interval = self.last[topic] - self.first[topic] if count > 1 else 0
        return (count - 1) / interval if interval > 0 else 0.0

    def assert_effects(self):
        """A readback only proves the sensor agreed; the stream proves it obeyed."""
        from .effects import check

        return check(
            self.params,
            self.profile.limits,
            self.profile.bench,
            self.profile.ranges,
            self.effect,
            self.rate("seyond_points"),
            self.max_skew_s,
        )

    def reset_measurement(self):
        self.counts.clear()
        self.first.clear()
        self.last.clear()
        self.max_gap.clear()
        self.last_stamp.clear()
        self.effect.clear()
        self.max_skew_s = 0.0

    def reset_rss(self):
        """Begin RSS growth measurement again, so warmup is outside the budget."""
        self.rss_first = None
        self.rss_samples.clear()

    def metrics(self):
        return dict(
            counts=self.counts,
            max_gap_s=self.max_gap,
            packets=self.packet_count,
            diagnostics=self.diag,
            rss_peak_mb=self.rss_peak,
            rss_growth_mb=(self.rss_samples[-1][1] - self.rss_first) if self.rss_samples else 0,
            capture_records=self.capture.records if self.capture else 0,
            capture_full=self.capture.full if self.capture else False,
        )

    def close(self):
        from .process import stop

        failure = None
        try:
            if self.process:
                stop(self.process, group=True)
                self.log_thread.join(timeout=LOG_DRAIN_S)
                if self.process.returncode not in (0, -signal.SIGINT, 128 + signal.SIGINT):
                    failure = RuntimeError(f"Unclean ROS shutdown: {self.process.returncode}")
        finally:
            if self.capture:
                self.capture.close()
            self.executor.shutdown()
            self.node.destroy_node()
            self.context.shutdown()
        if failure:
            raise failure

    def __enter__(self):
        try:
            return self.start()
        except BaseException:
            self.close()
            raise

    def __exit__(self, *exception):
        self.close()
