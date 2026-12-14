from copy import deepcopy
from pathlib import Path

import pytest

from nebula_hil.profile import Profile


@pytest.mark.parametrize("model", ["FalconK", "RobinW", "RobinE1X", "HummingbirdD1"])
def test_templates(model):
    path = Path(__file__).resolve().parents[1] / f"profiles/{model}.example.yaml"
    assert Profile.load(path).data["model"] == model


# Published Seyond documentation: Falcon Kinetic and Hummingbird D1 are 10 FPS,
# Robin E1X Plus is 10 Hz, Robin-W is 10-20 FPS. Only Falcon Kinetic lists NTP,
# and only Hummingbird D1 is limited to a single echo.
BOTH_DUALS = ["Dual", "Single", "StrongestFurthest"]
DOCUMENTED = {
    "FalconK": ([10.0], ["Host", "PTP", "NTP"], BOTH_DUALS),
    "RobinW": ([10.0, 20.0], ["Host", "PTP"], BOTH_DUALS),
    "RobinE1X": ([10.0], ["Host", "PTP"], BOTH_DUALS),
    "HummingbirdD1": ([10.0], ["Host", "PTP"], ["Single"]),
}


@pytest.mark.parametrize("model", sorted(DOCUMENTED))
def test_templates_match_documented_capabilities(model):
    path = Path(__file__).resolve().parents[1] / f"profiles/{model}.example.yaml"
    matrix = Profile.load(path).data["matrix"]
    rate, sync, returns = DOCUMENTED[model]
    assert matrix["frame_rate"] == rate
    assert matrix["time_sync"] == sync
    assert sorted(matrix["return_mode"]) == returns
    # Every template must offer the full reflectance enum, including None.
    assert sorted(matrix["reflectance_mode"]) == ["Intensity", "None", "Reflectivity"]


@pytest.mark.parametrize(
    "model,setting,value,refused",
    [
        # A rate one model publishes is refused on a model that does not.
        ("RobinW", "frame_rate", 15.0, False),
        ("FalconK", "frame_rate", 15.0, True),
        ("RobinE1X", "frame_rate", 15.0, True),
        ("HummingbirdD1", "frame_rate", 15.0, True),
        ("RobinW", "frame_rate", 5.0, True),
        # 5 and 20 Hz are lidar_util's clamp, not Falcon Kinetic's datasheet.
        ("FalconK", "frame_rate", 5.0, True),
        ("FalconK", "frame_rate", 20.0, True),
        ("FalconK", "frame_rate", 10.0, False),
        # Hummingbird D1 reports a single echo only.
        ("HummingbirdD1", "return_mode", "Dual", True),
        ("RobinW", "return_mode", "Dual", False),
        # Only Falcon Kinetic lists NTP, and nobody lists GPS or a time file.
        ("FalconK", "time_sync", "NTP", False),
        ("RobinW", "time_sync", "NTP", True),
        ("FalconK", "time_sync", "GPS", True),
        ("RobinE1X", "time_sync", "File", True),
        # Falcon Kinetic manual 3.3.5 bounds the ROI centre; nobody else does.
        ("FalconK", "horizontal_roi", 20.0, False),
        ("FalconK", "horizontal_roi", 20.5, True),
        ("FalconK", "vertical_roi", -6.5, True),
        ("RobinW", "horizontal_roi", 45.0, False),
    ],
)
def test_a_profile_cannot_sweep_what_its_model_does_not_publish(
    make_profile, profile_data, model, setting, value, refused
):
    """Caught when the profile loads, not part-way through a run."""
    profile_data["model"] = model
    profile_data["parameters"]["sensor_model"] = model
    profile_data["parameters"]["return_mode"] = "Single"
    profile_data["matrix"] = {setting: [value]}
    if refused:
        with pytest.raises(ValueError):
            make_profile(profile_data)
    else:
        make_profile(profile_data)


def test_templates_are_not_one_file_copied(make_profile):
    import yaml

    root = Path(__file__).resolve().parents[1] / "profiles"
    matrices = {
        path.stem: yaml.safe_dump(yaml.safe_load(path.read_text())["matrix"])
        for path in root.glob("*.example.yaml")
    }
    assert len(set(matrices.values())) > 1, "Per-model templates must encode per-model limits"


@pytest.mark.parametrize(
    "model,name,value",
    [
        ("HummingbirdD1", "return_mode", "Dual"),
        ("FalconK", "frame_rate", 15.0),
        ("RobinW", "time_sync", "NTP"),
        ("RobinE1X", "time_sync", "GPS"),
        ("FalconK", "horizontal_roi", 21.0),
        ("FalconK", "vertical_roi", -7.0),
        ("FalconK", "frame_rate", False),
    ],
)
def test_baseline_must_satisfy_model_limits(make_profile, profile_data, model, name, value):
    profile_data["model"] = profile_data["parameters"]["sensor_model"] = model
    profile_data["matrix"] = {}
    profile_data["parameters"][name] = value
    with pytest.raises(ValueError, match=name):
        make_profile(profile_data)


@pytest.mark.parametrize(
    "key,value",
    [
        ("model", "EMX"),
        ("python", "python3"),
        ("nebula_source", "../nebula"),
        ("nebula_source", "${NEBULA_HIL_UNSET_VARIABLE}/nebula"),
        ("nebula_source", ""),
        ("ros_domain_id", 102),
        ("ros_domain_id", True),
        ("expected_serial", 123),
        ("unknown", 1),
        ("parameters", []),
        ("matrix", []),
        ("faults", []),
        ("receive", []),
        ("receive", {"unknown": 1}),
        ("receive", {"multicast_ip": "192.0.2.1"}),
        ("receive", {"udp_source_port": 0}),
        ("receive", {"udp_source_port": True}),
        ("enable_agnocast", "true"),
        ("bench", []),
        ("bench", {"unknown": True}),
        ("bench", {"multi_return": "yes"}),
        ("bench", {"host_traceable_clock": 1}),
        ("ranges", []),
        ("ranges", {"unknown": 1}),
        ("ranges", {"max_distance_m": 0}),
        ("ranges", {"max_distance_m": -5.0}),
        ("ranges", {"channels": 1.5}),
        ("ranges", {"channels": True}),
        ("ranges", {"max_point_time_s": "fast"}),
    ],
)
def test_invalid_top_level(make_profile, profile_data, key, value):
    profile_data[key] = value
    with pytest.raises(ValueError):
        make_profile(profile_data)


@pytest.mark.parametrize(
    "key,value",
    [
        ("setup_sensor", True),
        ("setup_sensor", "false"),
        ("launch_hw", False),
        ("sensor_model", "RobinW"),
        ("sensor_ip", "not-an-ip"),
        ("host_ip", "::1"),
        ("udp_port", 0),
        ("udp_port", 65536),
        ("udp_port", True),
        ("use_sensor_time", 1),
        ("frame_id", ""),
        ("return_mode", "invalid"),
    ],
)
def test_invalid_parameters(make_profile, profile_data, key, value):
    profile_data["parameters"][key] = value
    with pytest.raises(ValueError):
        make_profile(profile_data)


@pytest.mark.parametrize("value", [0, -1, float("nan"), float("inf"), True, "10"])
def test_invalid_limits(make_profile, profile_data, value):
    profile_data["limits"]["observe_s"] = value
    with pytest.raises(ValueError):
        make_profile(profile_data)


@pytest.mark.parametrize("value", [-1, 1.5, True, "0"])
def test_invalid_sequence_gap_budget(make_profile, profile_data, value):
    profile_data["limits"]["max_sequence_gaps"] = value
    with pytest.raises(ValueError):
        make_profile(profile_data)


def test_zero_sequence_gap_budget_allowed(make_profile, profile_data):
    profile_data["limits"]["max_sequence_gaps"] = 0
    assert make_profile(profile_data).limits["max_sequence_gaps"] == 0


@pytest.mark.parametrize(
    "matrix",
    [
        {"return_mode": ["unknown"]},
        {"frame_rate": [21]},
        {"frame_rate": [False]},
        {"time_sync": []},
        {"vertical_roi": [float("nan")]},
        {"return_mode": ["Single", "Single"]},
        {"unsupported": [1]},
    ],
)
def test_invalid_matrix(make_profile, profile_data, matrix):
    profile_data["matrix"] = matrix
    with pytest.raises(ValueError):
        make_profile(profile_data)


@pytest.mark.parametrize(
    "hooks",
    [
        {"down": "ip link down", "up": ["/bin/true"]},
        {"down": ["ip", "link"], "up": ["/bin/true"]},
        {"down": ["/bin/true"]},
        {"down": [], "up": ["/bin/true"]},
    ],
)
def test_reject_unsafe_hooks(make_profile, profile_data, hooks):
    profile_data["faults"] = {"link": hooks}
    with pytest.raises(ValueError):
        make_profile(profile_data)


def test_parameter_copy(make_profile):
    profile = make_profile()
    original = deepcopy(profile.parameters)
    profile.parameters["setup_sensor"] = True
    assert profile.parameters == original


def test_bench_capabilities_default_to_proving_nothing(make_profile, profile_data):
    """A profile that says nothing about its scene must not assert functional claims."""
    profile = make_profile(profile_data)
    assert profile.bench == {
        "multi_return": False,
        "varied_reflectance": False,
        "roi_steering": False,
        "host_traceable_clock": False,
    }


def test_declared_bench_capabilities_survive_loading(make_profile, profile_data):
    profile = make_profile(profile_data | {"bench": {"multi_return": True}})
    assert profile.bench["multi_return"] is True
    assert profile.bench["roi_steering"] is False


def test_functional_budgets_have_defaults_and_stay_positive(make_profile, profile_data):
    profile = make_profile(profile_data)
    assert profile.limits["frame_rate_tolerance"] == 0.2
    assert profile.limits["roi_tolerance_deg"] == 5.0
    assert profile.limits["max_clock_skew_s"] == 1.0
    with pytest.raises(ValueError):
        make_profile(profile_data | {"limits": {"frame_rate_tolerance": 0}})


def test_every_template_declares_its_bench_capabilities():
    """Operators must answer the scene questions explicitly, not inherit a guess."""
    paths = sorted((Path(__file__).resolve().parents[1] / "profiles").glob("*.example.yaml"))
    assert len(paths) == 4
    for path in paths:
        text = path.read_text()
        for name in ("multi_return", "varied_reflectance", "roi_steering", "host_traceable_clock"):
            assert f"  {name}: " in text, f"{path} does not mention bench.{name}"


def test_point_envelope_is_optional_and_absent_bounds_stay_absent(make_profile, profile_data):
    """An undeclared bound must not silently become a permissive default."""
    data = {key: value for key, value in profile_data.items() if key != "ranges"}
    assert make_profile(data).ranges == {}


def test_declared_point_envelope_survives_loading(make_profile, profile_data):
    profile = make_profile(profile_data | {"ranges": {"max_distance_m": 150.0}})
    assert profile.ranges == {"max_distance_m": 150.0}


def test_every_template_declares_a_published_maximum_range():
    paths = sorted((Path(__file__).resolve().parents[1] / "profiles").glob("*.example.yaml"))
    assert len(paths) == 4
    for path in paths:
        profile = Profile.load(path)
        assert profile.ranges.get("max_distance_m"), f"{path} declares no max_distance_m"
        assert profile.ranges.get("max_point_time_s"), f"{path} declares no max_point_time_s"


def test_template_ranges_differ_per_model():
    """One model's published envelope must never be copied onto another."""
    distances = {
        path.stem: Profile.load(path).ranges["max_distance_m"]
        for path in sorted(
            (Path(__file__).resolve().parents[1] / "profiles").glob("*.example.yaml")
        )
    }
    assert len(distances) == 4
    assert len(set(distances.values())) == len(distances), distances


@pytest.mark.parametrize("model", ["FalconK", "RobinW", "RobinE1X", "HummingbirdD1"])
def test_simulator_profiles_validate(model, nebula_source):
    root = Path(__file__).resolve().parents[1]
    profile = Profile.load(root / "profiles" / f"Simulator.{model}.yaml")
    assert profile.data["model"] == model
    assert profile.data["nebula_source"] == nebula_source
    calibration = profile.parameters["calibration_file"]
    if calibration:
        # Exactly where simulator/README.md tells the reader to generate it.
        assert Path(calibration).resolve() == (
            root / "simulator" / "generated" / f"{model}.anglehv.bin"
        )
    assert profile.parameters["sensor_ip"] == "127.0.0.1"
    assert profile.parameters["setup_sensor"] is False


def test_paths_expand_home_and_environment(make_profile, profile_data, monkeypatch, tmp_path):
    monkeypatch.setenv("HOME", str(tmp_path / "home"))
    monkeypatch.setenv("NEBULA_HIL_TABLES", str(tmp_path / "tables"))
    profile_data["nebula_source"] = "~/src/nebula"
    profile_data["parameters"]["calibration_file"] = "$NEBULA_HIL_TABLES/a.bin"
    profile = make_profile(profile_data)
    assert profile.data["nebula_source"] == str(tmp_path / "home/src/nebula")
    assert profile.parameters["calibration_file"] == str(tmp_path / "tables/a.bin")


def test_relative_calibration_is_taken_from_the_profile_folder(make_profile, profile_data):
    profile_data["parameters"]["calibration_file"] = "tables/a.bin"
    profile = make_profile(profile_data)
    assert profile.parameters["calibration_file"] == str(profile.path.parent / "tables/a.bin")


@pytest.mark.parametrize("value", [3, "$NEBULA_HIL_UNSET_VARIABLE/a.bin"])
def test_unusable_calibration_path_is_refused(make_profile, profile_data, value):
    profile_data["parameters"]["calibration_file"] = value
    with pytest.raises(ValueError, match="calibration_file"):
        make_profile(profile_data)
