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
    assert sum(bool(case.blocked) for case in cases(make_profile(profile_data))) == 10


def test_empty_selection(make_profile):
    with pytest.raises(ValueError):
        selected_cases(make_profile(), ["typo.*"])


def test_omitted_enum_values_are_blocked_not_absent(make_profile, profile_data):
    profile_data["matrix"]["time_sync"] = ["Host"]
    profile_data["matrix"]["reflectance_mode"] = ["Reflectivity"]
    plan = {case.name: case for case in cases(make_profile(profile_data))}
    for name in ("config.time_sync.PTP", "config.time_sync.GPS", "config.time_sync.File"):
        assert "absent from the profile matrix" in plan[name].blocked
    assert plan["config.reflectance_mode.None"].blocked
    assert not plan["config.reflectance_mode.Reflectivity"].blocked
    # A blocked value must never be admitted as a mutation.
    assert not plan["config.time_sync.GPS"].control


def test_every_supported_value_is_planned(make_profile):
    from nebula_hil.catalog import ENUMERATED

    plan = {case.name for case in cases(make_profile())}
    for key, values in ENUMERATED.items():
        for value in values:
            assert f"config.{key}.{value}" in plan, f"{key}={value} has no visible coverage"
