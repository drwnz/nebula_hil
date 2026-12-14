"""What an accepted setting must do to the stream, and what a bench can prove.

A readback only says the sensor agreed to a request. These checks say whether it
then behaved accordingly. Where the physical bench cannot demonstrate a setting,
the check records it as unproven rather than passing silently, so a green report
never claims coverage the scene could not supply.
"""

import math

#: nebula_core_common/nebula_common.hpp ReturnType, as published in return_type.
RETURN_TYPE_NAMES = {
    0: "UNKNOWN",
    1: "LAST",
    2: "FIRST",
    3: "STRONGEST",
    4: "FIRST_WEAK",
    5: "LAST_WEAK",
    6: "IDENTICAL",
    7: "SECOND",
    8: "SECONDSTRONGEST",
    9: "FIRST_STRONGEST",
    10: "LAST_STRONGEST",
}

#: classify_return() in seyond_decoder.cpp can emit only these under each wire
#: mode, so anything else proves the sensor is not in the mode it accepted.
RETURN_MODE_TYPES = {
    "Single": {"STRONGEST"},
    "Dual": {"STRONGEST", "SECONDSTRONGEST", "IDENTICAL"},
    "StrongestFurthest": {"STRONGEST", "LAST", "IDENTICAL"},
}

#: Types no other mode emits. IDENTICAL is excluded: it proves a multi-return
#: mode is active but not which one, so it cannot stand in for either.
RETURN_MODE_PROOF = {
    "Single": set(),
    "Dual": {"SECONDSTRONGEST"},
    "StrongestFurthest": {"LAST"},
}

#: seyond_config.py reflectance modes, as the profile spells them.
REFLECTANCE_MODES = {"None", "Intensity", "Reflectivity"}

#: Time sources whose offset this host can measure against its own clock.
HOST_TRACEABLE = {"Host", "PTP", "NTP"}

#: Per-point bounds that need a declared device envelope to be checkable.
RANGE_CHECKS = {
    "max_distance_m": "point range against the model's published maximum",
    "channels": "channel and ring indices against the model's channel count",
    "max_point_time_s": "scan-relative point timestamps against one frame",
}

#: seyond_config.py leaves the ROI untouched unless the profile moves it.
ROI_UNCHANGED = 10000.0


class Evidence:
    """Collects what the run proved and what the bench could not demonstrate."""

    def __init__(self):
        self.proven = {}
        self.unproven = {}

    def prove(self, setting, detail):
        self.proven[setting] = detail

    def skip(self, setting, reason):
        self.unproven[setting] = reason

    def to_dict(self):
        return {"proven": self.proven, "unproven": self.unproven}


def check_return_mode(params, bench, effect, evidence):
    mode = params.get("return_mode")
    if mode not in RETURN_MODE_TYPES:
        evidence.skip("return_mode", f"No documented return signature for {mode!r}")
        return
    observed = {RETURN_TYPE_NAMES.get(value, str(value)) for value in effect["return_types"]}
    foreign = observed - RETURN_MODE_TYPES[mode]
    if foreign:
        raise AssertionError(
            f"return_mode {mode} accepted, but the stream carries "
            f"{sorted(foreign)}, which only another return mode emits"
        )
    proof = RETURN_MODE_PROOF[mode] & observed
    if mode == "Single":
        # A multi-return mode also emits only STRONGEST when nothing returns a
        # second echo, so Single is shown only by a scene that would produce one.
        if bench["multi_return"]:
            evidence.prove(
                "return_mode",
                "Every point is a single strongest return, on a bench with second echoes",
            )
        else:
            evidence.skip(
                "return_mode",
                "Only strongest returns, which a multi-return mode also emits when "
                "the scene has no second echo; set bench.multi_return once the bench "
                "has a target that reliably produces a second return",
            )
    elif proof:
        evidence.prove("return_mode", f"Observed {sorted(proof)} returns")
    elif bench["multi_return"]:
        raise AssertionError(
            f"return_mode {mode} accepted, but no {sorted(RETURN_MODE_PROOF[mode])} "
            "return appeared although the bench declares multi-return targets"
        )
    else:
        evidence.skip(
            "return_mode",
            "Only first returns in this scene; set bench.multi_return once the "
            "bench has a target that reliably produces a second return",
        )


def check_reflectance_mode(params, bench, effect, evidence):
    mode = params.get("reflectance_mode")
    reported = effect.get("intensity")
    if mode not in REFLECTANCE_MODES:
        # An absent setting is not the mode literally named None.
        evidence.skip("reflectance_mode", f"No documented intensity signature for {mode!r}")
        return
    if reported is None:
        evidence.skip("reflectance_mode", "The cloud publishes no intensity field")
        return
    low, high, mean, distinct = reported
    detail = f"intensity {low:.0f}..{high:.0f}, mean {mean:.1f}"
    if mode == "None":
        # The published documentation defines no observable signature for None,
        # so the measurement is recorded for comparison and asserted against
        # nothing. Compare it with the Intensity and Reflectivity cases by hand.
        evidence.skip("reflectance_mode", f"None has no documented signature; {detail}")
    elif distinct > 1:
        evidence.prove("intensity_variation", f"Published intensity varies: {detail}")
        evidence.skip("reflectance_mode", f"Variation alone cannot distinguish modes; {detail}")
    elif bench["varied_reflectance"]:
        raise AssertionError(
            f"reflectance_mode {mode} accepted, but every point reports {low:.0f} "
            "although the bench declares surfaces of differing reflectivity"
        )
    else:
        evidence.skip(
            "reflectance_mode",
            f"{mode} reported one constant value ({detail}); set "
            "bench.varied_reflectance once the scene has contrasting surfaces",
        )


def check_frame_rate(params, limits, rate, evidence):
    configured = params.get("frame_rate")
    if not configured:
        evidence.skip("frame_rate", "Profile leaves the sensor's frame rate unchanged")
        return
    tolerance = limits["frame_rate_tolerance"]
    if abs(rate - configured) > configured * tolerance:
        raise AssertionError(
            f"frame_rate {configured} Hz accepted, but clouds arrive at "
            f"{rate:.2f} Hz, outside the {tolerance:.0%} budget"
        )
    evidence.prove("frame_rate", f"{rate:.2f} Hz of clouds against {configured} Hz requested")


def check_roi(params, limits, bench, effect, evidence):
    for setting, field in (("horizontal_roi", "azimuth"), ("vertical_roi", "elevation")):
        configured = params.get(setting)
        if configured is None or configured == ROI_UNCHANGED:
            evidence.skip(setting, "Profile leaves the ROI where the sensor already had it")
            continue
        reported = effect.get(field)
        if reported is None:
            evidence.skip(setting, f"The cloud publishes no {field} field")
            continue
        # Every supported model has a field of view below 180 degrees, so the
        # angle never wraps and the point-weighted mean is the density centre.
        centre = math.degrees(reported[2])
        if not bench["roi_steering"]:
            evidence.skip(
                setting,
                f"Density centres on {centre:.1f} deg; set bench.roi_steering once "
                "the scene is uniform enough for steering to be visible in it",
            )
            continue
        if abs(centre - configured) > limits["roi_tolerance_deg"]:
            raise AssertionError(
                f"{setting} {configured} deg accepted, but the point density "
                f"centres on {centre:.1f} deg"
            )
        evidence.prove(setting, f"Density centres on {centre:.1f} deg as requested")


def check_time_sync(params, limits, bench, skew, evidence):
    sync = params.get("time_sync")
    if not params.get("use_sensor_time"):
        evidence.skip(
            "time_sync",
            "Clouds are stamped with the host receive time; set use_sensor_time "
            "to observe the sensor's own clock",
        )
        return
    if sync not in HOST_TRACEABLE:
        evidence.skip("time_sync", f"{sync} is traceable to a source this host cannot read")
        return
    if not bench["host_traceable_clock"]:
        evidence.skip(
            "time_sync",
            f"Sensor stamps run {skew:.3f} s from this host; set "
            "bench.host_traceable_clock once the sensor shares the host's time source",
        )
        return
    if skew > limits["max_clock_skew_s"]:
        raise AssertionError(
            f"time_sync {sync} accepted, but sensor stamps run {skew:.3f} s from "
            f"this host, past the {limits['max_clock_skew_s']} s budget"
        )
    evidence.prove("time_sync", f"{sync} stamps within {skew:.3f} s of the host clock")


def check_point_ranges(ranges, evidence):
    """Record which declared per-point bounds every cloud was held to.

    The contract checks that need no envelope - intensity width, the published
    return-type enum, the angle contracts, distance against the coordinates and
    the saturated-timestamp ceiling - run on every cloud and fail the case
    directly, so they are not listed here.
    """
    for name, detail in RANGE_CHECKS.items():
        setting = f"ranges.{name}"
        if ranges.get(name) is None:
            evidence.skip(setting, f"Not declared, so {detail} went unchecked")
        else:
            evidence.prove(setting, f"Every point checked: {detail} ({ranges[name]})")


def check(params, limits, bench, ranges, effect, rate, skew):
    """Raise on a setting the sensor accepted and did not apply; return evidence."""
    evidence = Evidence()
    if not effect.get("clouds"):
        raise AssertionError("No measured clouds; settings cannot be confirmed from the stream")
    check_return_mode(params, bench, effect, evidence)
    check_reflectance_mode(params, bench, effect, evidence)
    check_frame_rate(params, limits, rate, evidence)
    check_roi(params, limits, bench, effect, evidence)
    check_time_sync(params, limits, bench, skew, evidence)
    check_point_ranges(ranges, evidence)
    return evidence.to_dict()
