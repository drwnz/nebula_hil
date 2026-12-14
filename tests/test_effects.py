import math

import pytest

from nebula_hil.effects import ROI_UNCHANGED, check

LIMITS = {"frame_rate_tolerance": 0.2, "roi_tolerance_deg": 5.0, "max_clock_skew_s": 1.0}
BENCH = dict.fromkeys(
    ("multi_return", "varied_reflectance", "roi_steering", "host_traceable_clock"), False
)
PARAMS = {
    "return_mode": "Single",
    "reflectance_mode": "Reflectivity",
    "frame_rate": 0.0,
    "horizontal_roi": ROI_UNCHANGED,
    "vertical_roi": ROI_UNCHANGED,
    "time_sync": "Host",
    "use_sensor_time": False,
}
EFFECT = {
    "clouds": 100,
    "points": 100_000,
    "return_types": {3},
    "intensity": (0.0, 255.0, 100.0, 120),
    "azimuth": (-1.0, 1.0, 0.0, 5000),
    "elevation": (-0.2, 0.2, 0.0, 400),
}


RANGES = {"max_distance_m": 500.0, "channels": 512, "max_point_time_s": 0.2}


def run(params=None, bench=None, effect=None, rate=10.0, skew=0.0, limits=None, ranges=None):
    return check(
        PARAMS | (params or {}),
        LIMITS | (limits or {}),
        BENCH | (bench or {}),
        RANGES if ranges is None else ranges,
        EFFECT | (effect or {}),
        rate,
        skew,
    )


def test_a_stream_matching_the_settings_passes():
    evidence = run(bench={"multi_return": True})
    assert "return_mode" in evidence["proven"]
    assert "intensity_variation" in evidence["proven"]
    assert "reflectance_mode" in evidence["unproven"]


@pytest.mark.parametrize("mode", ["Intensity", "Reflectivity"])
def test_unchanged_intensity_is_not_proof_of_mode_application(mode):
    evidence = run({"reflectance_mode": mode}, {"varied_reflectance": True})
    assert "reflectance_mode" not in evidence["proven"]
    assert "cannot distinguish" in evidence["unproven"]["reflectance_mode"]


def test_no_clouds_cannot_confirm_anything():
    with pytest.raises(AssertionError, match="No measured clouds"):
        run(effect={"clouds": 0})


@pytest.mark.parametrize(
    "mode, foreign",
    [("Single", {1}), ("Single", {8}), ("Dual", {1}), ("StrongestFurthest", {8})],
)
def test_a_return_type_no_other_mode_emits_fails(mode, foreign):
    with pytest.raises(AssertionError, match="only another return mode"):
        run({"return_mode": mode}, effect={"return_types": {3} | foreign})


def test_single_return_is_proved_by_the_absence_of_the_others():
    evidence = run(bench={"multi_return": True})
    assert "single strongest" in evidence["proven"]["return_mode"]


def test_single_return_without_second_echoes_is_only_accepted():
    """A sensor stuck in Dual emits only STRONGEST in a scene with no second echo."""
    evidence = run({"return_mode": "Single"}, effect={"return_types": {3}})
    assert "return_mode" not in evidence["proven"]
    assert "bench.multi_return" in evidence["unproven"]["return_mode"]


@pytest.mark.parametrize("mode, proof", [("Dual", 8), ("StrongestFurthest", 1)])
def test_a_multi_return_mode_is_proved_by_its_own_return_type(mode, proof):
    evidence = run({"return_mode": mode}, effect={"return_types": {3, proof}})
    assert "return_mode" in evidence["proven"]


def test_identical_returns_do_not_prove_which_multi_return_mode_is_active():
    # IDENTICAL is legal under both, so it must not stand in for either.
    evidence = run({"return_mode": "Dual"}, effect={"return_types": {3, 6}})
    assert "return_mode" in evidence["unproven"]


def test_a_scene_without_second_returns_reports_the_mode_unproven():
    evidence = run({"return_mode": "Dual"}, effect={"return_types": {3}})
    assert "bench.multi_return" in evidence["unproven"]["return_mode"]


def test_a_declared_multi_return_bench_must_actually_show_one():
    with pytest.raises(AssertionError, match="no \\['SECONDSTRONGEST'\\] return appeared"):
        run({"return_mode": "Dual"}, {"multi_return": True}, {"return_types": {3}})


def test_constant_intensity_is_unproven_until_the_scene_can_show_otherwise():
    evidence = run(effect={"intensity": (7.0, 7.0, 7.0, 1)})
    assert "bench.varied_reflectance" in evidence["unproven"]["reflectance_mode"]


def test_a_declared_varied_scene_must_not_report_one_constant_value():
    with pytest.raises(AssertionError, match="every point reports 7"):
        run({}, {"varied_reflectance": True}, {"intensity": (7.0, 7.0, 7.0, 1)})


def test_reflectance_none_is_recorded_rather_than_asserted():
    evidence = run({"reflectance_mode": "None"}, {"varied_reflectance": True})
    assert "no documented signature" in evidence["unproven"]["reflectance_mode"]


def test_a_cloud_without_intensity_cannot_show_the_reflectance_mode():
    effect = {key: value for key, value in EFFECT.items() if key != "intensity"}
    assert (
        "intensity field"
        in check(PARAMS, LIMITS, BENCH, RANGES, effect, 10.0, 0.0)["unproven"]["reflectance_mode"]
    )


def test_an_unchanged_frame_rate_claims_nothing():
    assert "unchanged" in run()["unproven"]["frame_rate"]


@pytest.mark.parametrize("rate", [10.0, 8.5, 11.5])
def test_a_rate_within_the_budget_passes(rate):
    assert "frame_rate" in run({"frame_rate": 10.0}, rate=rate)["proven"]


@pytest.mark.parametrize("rate", [7.0, 13.0, 0.0])
def test_a_sensor_that_accepts_a_rate_and_ignores_it_fails(rate):
    with pytest.raises(AssertionError, match="clouds arrive at"):
        run({"frame_rate": 10.0}, rate=rate)


def test_a_tighter_tolerance_narrows_the_accepted_rate():
    with pytest.raises(AssertionError):
        run({"frame_rate": 10.0}, rate=10.9, limits={"frame_rate_tolerance": 0.05})


def test_an_untouched_roi_claims_nothing():
    evidence = run()
    assert "leaves the ROI" in evidence["unproven"]["horizontal_roi"]
    assert "leaves the ROI" in evidence["unproven"]["vertical_roi"]


def test_roi_steering_is_recorded_until_the_scene_can_show_it():
    evidence = run({"horizontal_roi": 30.0})
    assert "bench.roi_steering" in evidence["unproven"]["horizontal_roi"]


def test_a_steering_scene_proves_the_roi_moved():
    effect = {"azimuth": (-1.0, 1.0, math.radians(28.0), 5000)}
    evidence = run({"horizontal_roi": 30.0}, {"roi_steering": True}, effect)
    assert "horizontal_roi" in evidence["proven"]


def test_a_steering_scene_fails_when_the_density_stays_put():
    with pytest.raises(AssertionError, match="centres on 0.0 deg"):
        run({"horizontal_roi": 30.0}, {"roi_steering": True})


def test_host_stamped_clouds_cannot_show_the_sync_mode():
    assert "use_sensor_time" in run()["unproven"]["time_sync"]


def test_a_source_this_host_cannot_read_is_recorded_not_asserted():
    evidence = run({"use_sensor_time": True, "time_sync": "GPS"}, {"host_traceable_clock": True})
    assert "cannot read" in evidence["unproven"]["time_sync"]


def test_an_untraceable_bench_records_the_measured_skew():
    evidence = run({"use_sensor_time": True, "time_sync": "PTP"}, skew=4.5)
    assert "4.500 s" in evidence["unproven"]["time_sync"]


def test_a_traceable_clock_proves_the_sync_mode():
    evidence = run(
        {"use_sensor_time": True, "time_sync": "PTP"}, {"host_traceable_clock": True}, skew=0.01
    )
    assert "PTP" in evidence["proven"]["time_sync"]


def test_a_traceable_clock_fails_on_an_unsynchronised_sensor():
    with pytest.raises(AssertionError, match="past the 1.0 s budget"):
        run(
            {"use_sensor_time": True, "time_sync": "PTP"},
            {"host_traceable_clock": True},
            skew=30.0,
        )


def test_an_absent_reflectance_mode_is_not_the_mode_named_none():
    """A missing setting must not be read as the literal mode 'None'."""
    params = {key: value for key, value in PARAMS.items() if key != "reflectance_mode"}
    evidence = check(params, LIMITS, BENCH, RANGES, EFFECT, 10.0, 0.0)
    assert "No documented intensity signature" in evidence["unproven"]["reflectance_mode"]


def test_an_absent_return_mode_claims_nothing():
    params = {key: value for key, value in PARAMS.items() if key != "return_mode"}
    evidence = check(params, LIMITS, BENCH, RANGES, EFFECT, 10.0, 0.0)
    assert "No documented return signature" in evidence["unproven"]["return_mode"]


def test_declared_point_bounds_are_recorded_as_enforced():
    evidence = run()
    assert "Every point checked" in evidence["proven"]["ranges.max_distance_m"]
    assert "512" in evidence["proven"]["ranges.channels"]


def test_an_undeclared_point_bound_is_reported_as_unchecked():
    evidence = run(ranges={"max_distance_m": 50.0})
    assert "ranges.max_distance_m" in evidence["proven"]
    assert "went unchecked" in evidence["unproven"]["ranges.channels"]
    assert "went unchecked" in evidence["unproven"]["ranges.max_point_time_s"]
