"""Strict, hardware-specific acceptance contracts; no guessed firmware capabilities."""

import ipaddress
import math
import os
from dataclasses import dataclass
from pathlib import Path

import yaml

from .effects import ROI_UNCHANGED

MODELS = {"FalconK", "RobinW", "RobinE1X", "HummingbirdD1"}
SETTINGS = {
    "return_mode": {"Single", "Dual", "StrongestFurthest"},
    "reflectance_mode": {"None", "Intensity", "Reflectivity"},
    "time_sync": {"Host", "PTP", "GPS", "File", "NTP"},
    "frame_rate": None,
    "horizontal_roi": None,
    "vertical_roi": None,
}
#: What each model's documentation publishes, mirroring the table the driver
#: enforces in nebula_seyond_common and the one in docs/validation.md. A profile
#: that sweeps a value outside these is refused when it is loaded, rather than
#: failing part-way through a run.
MODEL_LIMITS = {
    "FalconK": {
        "frame_rate": (10.0, 10.0),
        "return_mode": {"Single", "Dual", "StrongestFurthest"},
        "time_sync": {"Host", "PTP", "NTP"},
        "roi": (20.0, 6.0),
    },
    "RobinW": {
        "frame_rate": (10.0, 20.0),
        "return_mode": {"Single", "Dual", "StrongestFurthest"},
        "time_sync": {"Host", "PTP"},
        "roi": None,
    },
    "RobinE1X": {
        "frame_rate": (10.0, 10.0),
        "return_mode": {"Single", "Dual", "StrongestFurthest"},
        "time_sync": {"Host", "PTP"},
        "roi": None,
    },
    "HummingbirdD1": {
        "frame_rate": (10.0, 10.0),
        # Hummingbird D1 user manual: "Echo Mode: Single Echo".
        "return_mode": {"Single"},
        "time_sync": {"Host", "PTP"},
        "roi": None,
    },
}
#: The widest band any model publishes, for the paths that have no model in hand.
WIDEST_FRAME_RATES = (
    min(limits["frame_rate"][0] for limits in MODEL_LIMITS.values()),
    max(limits["frame_rate"][1] for limits in MODEL_LIMITS.values()),
)
FAULTS = {"link", "power", "ptp", "control_plane"}
RECEIVE = {"multicast_ip", "udp_source_port"}
#: What the physical bench can demonstrate. Each false turns the matching
#: functional check into recorded evidence instead of an assertion.
BENCH = {"multi_return", "varied_reflectance", "roi_steering", "host_traceable_clock"}
#: Per-point field envelope approved against the model's published documentation.
#: An omitted bound is reported as unchecked, never assumed to be satisfied.
RANGES = {"max_distance_m", "channels", "max_point_time_s"}


def validate_setting(name, value, model=None):
    """Check one setting, against a model's published limits when one is known.

    Without a model the widest band any Seyond publishes is used, so values read
    back from a device are still bounded without guessing which part sent them.
    """
    limits = MODEL_LIMITS[model] if model else None
    if name not in SETTINGS:
        raise ValueError(f"Unsupported setting: {name}")
    if SETTINGS[name] is not None:
        allowed = limits[name] if limits and name in limits else SETTINGS[name]
        if not isinstance(value, str) or value not in allowed:
            raise ValueError(f"{model or 'Seyond'} does not support {name} {value!r}")
    elif isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{name} requires finite numbers")
    elif name == "frame_rate":
        low, high = limits["frame_rate"] if limits else WIDEST_FRAME_RATES
        if not low <= value <= high:
            raise ValueError(
                f"{model or 'Seyond'} publishes frame_rate {low:g}..{high:g} Hz, not {value:g}"
            )
    elif limits and limits["roi"] is not None:
        bound = limits["roi"][0 if name == "horizontal_roi" else 1]
        if abs(value) > bound:
            raise ValueError(f"{model} moves {name} {bound:g} degrees either way, not {value:g}")


def expand_path(value, name, base=None):
    """Expand `~` and `$VARS`, so committed profiles name no one's home directory.

    A path left relative is taken from `base`, the profile's folder; without a
    base it is refused, so nothing silently depends on the working directory.
    """
    if not isinstance(value, str) or not value:
        raise ValueError(f"{name} must be a nonempty path")
    expanded = os.path.expanduser(os.path.expandvars(value))
    if "$" in expanded:
        raise ValueError(f"{name}: an environment variable in {value!r} is not set")
    path = Path(expanded)
    if path.is_absolute():
        return str(path)
    if base is None:
        raise ValueError(f"{name} must be an absolute path")
    return str(base / path)


def positive(value, name):
    # bool is an int subclass, so it must be rejected before the numeric checks.
    numeric = isinstance(value, (float, int)) and not isinstance(value, bool)
    if not numeric or not math.isfinite(value) or value <= 0:
        raise ValueError(f"{name} must be a finite positive number")
    return value


@dataclass(frozen=True)
class Profile:
    path: Path
    data: dict

    @classmethod
    def load(cls, path):
        path = Path(path).resolve()
        data = yaml.safe_load(path.read_text())
        if not isinstance(data, dict):
            raise ValueError("Profile must be a mapping")
        allowed = {
            "model",
            "expected_serial",
            "nebula_source",
            "python",
            "parameters",
            "limits",
            "matrix",
            "faults",
            "receive",
            "bench",
            "ranges",
            "ros_domain_id",
            "enable_agnocast",
            "notes",
        }
        if set(data) - allowed:
            raise ValueError(f"Unknown profile keys: {sorted(set(data) - allowed)}")
        if data.get("model") not in MODELS:
            raise ValueError(f"model must be one of {sorted(MODELS)}")
        for name in ("nebula_source", "python"):
            data[name] = expand_path(data.get(name), name)
        serial = data.get("expected_serial", "")
        if not isinstance(serial, str):
            raise ValueError("expected_serial must be a string")
        params = data.get("parameters")
        if not isinstance(params, dict):
            raise ValueError("parameters must be a mapping")
        calibration = params.get("calibration_file", "")
        if not isinstance(calibration, str):
            raise ValueError("calibration_file must be a path string")
        if calibration:
            params["calibration_file"] = expand_path(calibration, "calibration_file", path.parent)
        if params.get("sensor_model") != data["model"]:
            raise ValueError("model and parameters.sensor_model must match")
        for name in ("sensor_ip", "host_ip"):
            ipaddress.IPv4Address(params.get(name, ""))
        if not isinstance(params.get("frame_id"), str) or not params["frame_id"]:
            raise ValueError("frame_id is required")
        if params.get("setup_sensor") is not False:
            raise ValueError(
                "parameters.setup_sensor must be false; active tests opt in separately"
            )
        if params.get("launch_hw") is not True:
            raise ValueError("parameters.launch_hw must be true")
        if type(params.get("use_sensor_time")) is not bool:
            raise ValueError("use_sensor_time must be explicit boolean")
        if params.get("return_mode") not in SETTINGS["return_mode"]:
            raise ValueError("An explicit valid return_mode is required")
        for name in SETTINGS.keys() & params.keys():
            value = params[name]
            if type(value) in (int, float) and (
                (name == "frame_rate" and value == 0)
                or (name.endswith("roi") and value == ROI_UNCHANGED)
            ):
                continue
            validate_setting(name, value, data["model"])
        for name in ("udp_port", "udp_message_port", "udp_status_port"):
            if type(params.get(name)) is not int or not 1 <= params[name] <= 65535:
                raise ValueError(f"{name} must be in 1..65535")
        if type(data.setdefault("enable_agnocast", False)) is not bool:
            raise ValueError("enable_agnocast must be an explicit boolean")
        receive = data.get("receive")
        receive = {} if receive is None else receive
        if not isinstance(receive, dict) or set(receive) - RECEIVE:
            raise ValueError(f"receive accepts only {sorted(RECEIVE)}")
        if "multicast_ip" in receive:
            group = receive["multicast_ip"]
            if not isinstance(group, str) or not ipaddress.IPv4Address(group).is_multicast:
                raise ValueError("receive.multicast_ip must be an IPv4 group in 224.0.0.0/4")
        if "udp_source_port" in receive:
            port = receive["udp_source_port"]
            if type(port) is not int or not 1 <= port <= 65535:
                raise ValueError("receive.udp_source_port must be in 1..65535")
        data["receive"] = receive
        bench = data.get("bench")
        bench = {} if bench is None else bench
        if not isinstance(bench, dict) or set(bench) - BENCH:
            raise ValueError(f"bench accepts only {sorted(BENCH)}")
        for name in sorted(BENCH):
            if type(bench.setdefault(name, False)) is not bool:
                raise ValueError(f"bench.{name} must be an explicit boolean")
        data["bench"] = bench
        ranges = data.get("ranges")
        ranges = {} if ranges is None else ranges
        if not isinstance(ranges, dict) or set(ranges) - RANGES:
            raise ValueError(f"ranges accepts only {sorted(RANGES)}")
        for name, value in ranges.items():
            positive(value, f"ranges.{name}")
        if "channels" in ranges and type(ranges["channels"]) is not int:
            raise ValueError("ranges.channels must be a positive integer")
        data["ranges"] = ranges
        domain = data.get("ros_domain_id")
        if type(domain) is not int or not 0 <= domain <= 101:
            raise ValueError("Use a dedicated ros_domain_id in 0..101")
        limits = data.get("limits", {})
        defaults = dict(
            observe_s=10,
            discovery_s=20,
            recovery_s=60,
            reboot_s=120,
            fault_s=5,
            soak_s=600,
            min_clouds=3,
            min_rate_hz=1,
            max_gap_s=3,
            max_rss_mb=1024,
            max_rss_growth_mb=128,
            max_sequence_gaps=0,
            frame_rate_tolerance=0.2,
            roi_tolerance_deg=5.0,
            max_clock_skew_s=1.0,
            capture_mb=64,
            command_s=120,
            restart_cycles=3,
            late_subscriber_s=3,
        )
        if not isinstance(limits, dict) or set(limits) - defaults.keys():
            raise ValueError("Unknown limits; consult the example profile")
        limits = defaults | limits
        gaps = limits["max_sequence_gaps"]
        if type(gaps) is not int or gaps < 0:
            raise ValueError("max_sequence_gaps must be a non-negative integer")
        for name, value in limits.items():
            if name != "max_sequence_gaps":
                positive(value, name)
        for name in ("min_clouds", "restart_cycles"):
            if type(limits[name]) is not int:
                raise ValueError(f"{name} must be an integer")
        data["limits"] = limits
        matrix = data.get("matrix", {})
        if not isinstance(matrix, dict) or set(matrix) - SETTINGS.keys():
            raise ValueError("Unknown matrix setting")
        for setting, values in matrix.items():
            if not isinstance(values, list) or not values:
                raise ValueError(f"{setting} requires a nonempty value list")
            if len(values) > 64 or len({str(value) for value in values}) != len(values):
                raise ValueError(f"{setting} has too many or duplicate values")
            for value in values:
                validate_setting(setting, value, data["model"])
        faults = data.get("faults", {})
        if not isinstance(faults, dict) or set(faults) - FAULTS:
            raise ValueError("Unknown fault")
        for name, hooks in faults.items():
            if not isinstance(hooks, dict) or set(hooks) != {"down", "up"}:
                raise ValueError(f"{name} requires down and up argv lists")
            for command in hooks.values():
                if (
                    not isinstance(command, list)
                    or not command
                    or not all(isinstance(x, str) and x for x in command)
                ):
                    raise ValueError("Fault hooks must be nonempty argv lists, never shell strings")
                if not Path(command[0]).is_absolute():
                    raise ValueError("Fault hook executables must use absolute paths")
        return cls(path, data)

    @property
    def limits(self):
        return self.data["limits"]

    @property
    def capture_bytes(self):
        """The capture read and write budget in bytes, from the declared capture_mb."""
        return int(self.limits["capture_mb"] * 1024**2)

    @property
    def ranges(self):
        return self.data["ranges"]

    @property
    def bench(self):
        return self.data["bench"]

    @property
    def parameters(self):
        return self.data["parameters"].copy()
