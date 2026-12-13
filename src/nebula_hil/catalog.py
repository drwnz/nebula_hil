"""Every planned test has visible admission requirements and acceptance scope."""

import math
from dataclasses import asdict, dataclass
from itertools import product

from .profile import MODEL_LIMITS, SETTINGS

#: Settings whose supported values are a closed set, so omissions are reportable.
ENUMERATED = {name: values for name, values in SETTINGS.items() if values}


@dataclass(frozen=True)
class Case:
    name: str
    operation: str
    feature: str
    settings: dict | None = None
    overrides: dict | None = None
    control: bool = False
    disruptive: bool = False
    stress: bool = False
    fault: str | None = None
    blocked: str = ""

    def admission(self, args):
        if self.blocked:
            return self.blocked
        for field, option in (
            ("control", "allow_control"),
            ("disruptive", "allow_disruption"),
            ("stress", "stress"),
        ):
            if getattr(self, field) and not getattr(args, option, False):
                return f"requires --{option.replace('_', '-')}"
        if self.fault and not getattr(args, "allow_external_faults", False):
            return "requires --allow-external-faults"
        return ""

    def to_dict(self):
        return asdict(self)


def receive_cases(profile):
    """Alternative receive paths the sensor must already be configured to use."""
    receive = profile.data.get("receive", {})
    group = receive.get("multicast_ip")
    port = receive.get("udp_source_port")
    return [
        Case(
            "ros.multicast",
            "receive",
            "Multicast group reception and receive-endpoint diagnostics",
            overrides={"multicast_ip": group} if group else None,
            blocked=""
            if group
            else "No receive.multicast_ip; the sensor must already stream to a group",
        ),
        Case(
            "ros.udp_source_port",
            "receive",
            "Reception filtered to the sensor's UDP source port",
            overrides={"udp_source_port": port} if port else None,
            blocked=""
            if port
            else "No receive.udp_source_port; declare the sensor's UDP source port",
        ),
        Case(
            "ros.clock.live_sensor",
            "receive",
            "Sensor-time stamping against live hardware, not only replay",
            overrides={"use_sensor_time": True},
        ),
    ]


def cases(profile, combinations=False):
    result = [
        Case("cli.readback", "readback", "CLI device/config/status readback"),
        Case("ros.passive", "live", "ROS clouds, packet recording, fields, rates, diagnostics"),
        Case("ros.launch", "launch", "Shipped ROS launch file with explicit safe overrides"),
        *receive_cases(profile),
        Case(
            "python.offline", "offline", "Python CDR/object, batching, reset, invalid input parity"
        ),
        Case("ros.replay", "replay", "ROS replay equals Python on identical recorded packets"),
        Case(
            "ros.clock.receive",
            "clock_replay",
            "Recorded receive-time selection in ROS/Python",
            {"use_sensor_time": False},
        ),
        Case(
            "ros.clock.sensor",
            "clock_replay",
            "Sensor-time selection in ROS/Python",
            {"use_sensor_time": True},
        ),
        Case("ros.late_subscriber", "late", "Decode continuity while no cloud subscriber exists"),
        Case(
            "ros.restart",
            "restart",
            "Repeated graceful driver stop/start and port release",
            disruptive=True,
        ),
        Case(
            "ros.soak",
            "soak",
            "Sustained all-output traffic, RSS, rate and gap budgets",
            stress=True,
        ),
        Case("cli.download", "download", "Calibration download and decode consumption"),
        Case(
            "ros.active",
            "active",
            "ROS hardware setup, control readback and streaming",
            control=True,
            disruptive=True,
        ),
        # Recovery from the sensor's own control plane. Unlike fault.*, these need no
        # managed switch, PDU or grandmaster, so an ordinary bench still gets coverage.
        Case(
            "recovery.driver",
            "driver_recovery",
            "Same-process receiver/decoder recovery and resumed publication on every output",
            disruptive=True,
        ),
        Case(
            "recovery.stream_restart",
            "stream_control",
            "Streaming stop/start, outage reporting and configuration survival",
            control=True,
            disruptive=True,
        ),
        Case(
            "recovery.reboot",
            "reboot",
            "Sensor reboot, stream recovery and configuration survival",
            control=True,
            disruptive=True,
        ),
    ]
    for key in (
        "return_mode",
        "reflectance_mode",
        "frame_rate",
        "horizontal_roi",
        "vertical_roi",
        "time_sync",
    ):
        values = profile.data.get("matrix", {}).get(key)
        if values is None:
            result.append(
                Case(
                    f"config.{key}",
                    "configure",
                    key,
                    blocked="No firmware-verified matrix values in profile",
                )
            )
            continue
        for value in values:
            result.append(
                Case(
                    f"config.{key}.{value}",
                    "configure",
                    key,
                    {key: value},
                    # Host-stamped clouds would hide the sync mode entirely: the
                    # sensor's own clock is the only place time_sync is visible.
                    overrides={"use_sensor_time": True} if key == "time_sync" else None,
                    control=True,
                    disruptive=True,
                )
            )
        # A value the driver accepts but the profile omits is untested coverage,
        # not absent coverage. Report it so no campaign silently narrows itself.
        # A value this model does not publish is neither: say so, rather than
        # inviting an operator to add coverage the sensor cannot give them.
        published = MODEL_LIMITS[profile.data["model"]].get(key)
        omitted = ENUMERATED.get(key, set()) - {str(value) for value in values}
        for value in sorted(omitted):
            result.append(
                Case(
                    f"config.{key}.{value}",
                    "configure",
                    key,
                    blocked=(
                        "Supported by the driver but absent from the profile matrix"
                        if published is None or value in published
                        else f"Not published for {profile.data['model']}; the driver refuses it"
                    ),
                )
            )
    for fault, feature in (
        ("link", "Packet silence, stale diagnostics and link recovery"),
        ("power", "Device power-cycle and stream recovery"),
        ("ptp", "PTP lock loss and reacquisition"),
        ("control_plane", "Passive UDP survives control-plane outage"),
    ):
        hooks = profile.data.get("faults", {}).get(fault)
        reason = "" if hooks else "No lab-specific down/up hooks configured"
        if fault == "ptp" and profile.parameters.get("time_sync") != "PTP":
            reason = "PTP fault acceptance requires baseline time_sync: PTP and a real grandmaster"
        result.append(
            Case(
                f"fault.{fault}",
                "fault",
                feature,
                control=True,
                disruptive=True,
                fault=fault,
                blocked=reason,
            )
        )
    if combinations:
        matrix = profile.data.get("matrix", {})
        keys = sorted(matrix)
        if not keys:
            raise ValueError("Combination testing requires a nonempty matrix")
        if math.prod(len(matrix[key]) for key in keys) > 256:
            raise ValueError("Cartesian matrix exceeds 256 cases; split the lab profiles")
        for index, values in enumerate(product(*(matrix[key] for key in keys))):
            result.append(
                Case(
                    f"matrix.{index:03}",
                    "configure",
                    "Explicit Cartesian setting combination",
                    dict(zip(keys, values, strict=True)),
                    control=True,
                    disruptive=True,
                    stress=True,
                )
            )
    return result
