from types import SimpleNamespace

import pytest

from nebula_hil.catalog import Case, cases
from nebula_hil.runner import selected_cases


def flags(**options):
    return SimpleNamespace(
        allow_control=False,
        allow_disruption=False,
        stress=False,
        allow_external_faults=False,
        **options,
    )


@pytest.mark.parametrize(
    "case,reason",
    [
        (Case("x", "x", "x", control=True), "--allow-control"),
        (Case("x", "x", "x", disruptive=True), "--allow-disruption"),
        (Case("x", "x", "x", stress=True), "--stress"),
        (Case("x", "x", "x", fault="link"), "--allow-external-faults"),
        (Case("x", "x", "x", blocked="no fixture"), "no fixture"),
    ],
)
def test_admission(case, reason):
    assert reason in case.admission(flags())


def test_full_plan_unique_and_faults_blocked(make_profile):
    plan = cases(make_profile(), combinations=True)
    assert len({case.name for case in plan}) == len(plan)
    # FalconK: 3 return x 3 reflectance x 1 rate x 1 hroi x 1 vroi x 3 sync.
    assert sum(case.name.startswith("matrix.") for case in plan) == 27
    assert all(case.blocked for case in plan if case.fault)


def test_oversize_combinations(make_profile, profile_data):
    profile_data["matrix"]["horizontal_roi"] = list(range(10))
    with pytest.raises(ValueError, match="256"):
        cases(make_profile(profile_data), combinations=True)


def test_missing_matrix_visible(make_profile, profile_data):
    profile_data["matrix"] = {}
    blocked = {case.name for case in cases(make_profile(profile_data)) if case.blocked}
    # Six unconfigured settings, two undeclared receive paths and four external faults.
    assert blocked == {
        "config.return_mode",
        "config.reflectance_mode",
        "config.frame_rate",
        "config.horizontal_roi",
        "config.vertical_roi",
        "config.time_sync",
        "ros.multicast",
        "ros.udp_source_port",
        "fault.link",
        "fault.power",
        "fault.ptp",
        "fault.control_plane",
    }


def test_empty_selection(make_profile):
    with pytest.raises(ValueError):
        selected_cases(make_profile(), ["typo.*"])


def test_omitted_enum_values_are_blocked_not_absent(make_profile, profile_data):
    profile_data["matrix"]["time_sync"] = ["Host"]
    profile_data["matrix"]["reflectance_mode"] = ["Reflectivity"]
    plan = {case.name: case for case in cases(make_profile(profile_data))}
    assert "absent from the profile matrix" in plan["config.time_sync.PTP"].blocked
    # GPS and a time file are documented for no model, so neither is coverage
    # an operator could add: the report must not read as though it were.
    for name in ("config.time_sync.GPS", "config.time_sync.File"):
        assert "Not published" in plan[name].blocked
    assert plan["config.reflectance_mode.None"].blocked
    assert not plan["config.reflectance_mode.Reflectivity"].blocked
    # A blocked value must never be admitted as a mutation.
    assert not plan["config.time_sync.GPS"].control


def test_a_models_own_limits_decide_which_omissions_are_coverage(make_profile, profile_data):
    """Dual is coverage on Falcon Kinetic and an impossibility on Hummingbird D1."""
    profile_data["matrix"]["return_mode"] = ["Single"]
    plan = {case.name: case for case in cases(make_profile(profile_data))}
    assert "absent from the profile matrix" in plan["config.return_mode.Dual"].blocked
    profile_data["model"] = "HummingbirdD1"
    profile_data["parameters"]["sensor_model"] = "HummingbirdD1"
    profile_data["parameters"]["return_mode"] = "Single"
    profile_data["matrix"]["frame_rate"] = [10.0]
    profile_data["matrix"]["time_sync"] = ["Host"]
    plan = {case.name: case for case in cases(make_profile(profile_data))}
    assert "Not published for HummingbirdD1" in plan["config.return_mode.Dual"].blocked


def test_every_supported_value_is_planned(make_profile):
    from nebula_hil.catalog import ENUMERATED

    plan = {case.name for case in cases(make_profile())}
    for key, values in ENUMERATED.items():
        for value in values:
            assert f"config.{key}.{value}" in plan, f"{key}={value} has no visible coverage"


def test_receive_paths_need_declared_sensor_configuration(make_profile, profile_data):
    plan = {case.name: case for case in cases(make_profile(profile_data))}
    assert "must already stream to a group" in plan["ros.multicast"].blocked
    assert plan["ros.multicast"].overrides is None
    assert plan["ros.udp_source_port"].blocked
    # Live sensor-time needs no bench preparation, so it is always planned.
    assert plan["ros.clock.live_sensor"].overrides == {"use_sensor_time": True}
    assert not plan["ros.clock.live_sensor"].blocked

    profile_data["receive"] = {"multicast_ip": "239.192.0.10", "udp_source_port": 8010}
    plan = {case.name: case for case in cases(make_profile(profile_data))}
    assert plan["ros.multicast"].overrides == {"multicast_ip": "239.192.0.10"}
    assert plan["ros.udp_source_port"].overrides == {"udp_source_port": 8010}
    assert not plan["ros.multicast"].blocked and not plan["ros.udp_source_port"].blocked
    # Receive variants are passive: they must never demand mutation permissions.
    assert not any(plan[name].control for name in ("ros.multicast", "ros.udp_source_port"))


def test_time_sync_cases_observe_the_sensor_clock(make_profile):
    """Host-stamped clouds would make every sync mode look identical."""
    profile = make_profile()
    sync = [case for case in cases(profile) if case.name.startswith("config.time_sync.")]
    assert sync, "The template must plan time_sync cases"
    for case in sync:
        if case.blocked:
            continue
        assert case.overrides == {"use_sensor_time": True}


def test_other_setting_cases_do_not_change_the_clock_source(make_profile):
    profile = make_profile()
    for case in cases(profile):
        if case.operation == "configure" and not case.name.startswith("config.time_sync."):
            assert case.overrides is None
