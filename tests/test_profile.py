from copy import deepcopy
from pathlib import Path

import pytest

from nebula_hil.profile import Profile


@pytest.mark.parametrize("model", ["FalconK", "RobinW", "RobinE1X", "HummingbirdD1"])
def test_templates(model):
    path = Path(__file__).resolve().parents[1] / f"profiles/{model}.example.yaml"
    assert Profile.load(path).data["model"] == model


# Published Seyond documentation: Falcon Kinetic and Hummingbird D1 are 10 FPS,
# Robin E1X Plus is 10 Hz, Robin-W is 10-20 FPS. Only Falcon Kinetic lists NTP.
DOCUMENTED = {
    "FalconK": ([10.0], ["Host", "PTP", "NTP"]),
    "RobinW": ([10.0, 20.0], ["Host", "PTP"]),
    "RobinE1X": ([10.0], ["Host", "PTP"]),
    "HummingbirdD1": ([10.0], ["Host", "PTP"]),
}


@pytest.mark.parametrize("model", sorted(DOCUMENTED))
def test_templates_match_documented_capabilities(model):
    path = Path(__file__).resolve().parents[1] / f"profiles/{model}.example.yaml"
    matrix = Profile.load(path).data["matrix"]
    rate, sync = DOCUMENTED[model]
    assert matrix["frame_rate"] == rate
    assert matrix["time_sync"] == sync
    # Every template must offer the full reflectance enum, including None.
    assert sorted(matrix["reflectance_mode"]) == ["Intensity", "None", "Reflectivity"]


def test_templates_are_not_one_file_copied(make_profile):
    import yaml

    root = Path(__file__).resolve().parents[1] / "profiles"
    matrices = {
        path.stem: yaml.safe_dump(yaml.safe_load(path.read_text())["matrix"])
        for path in root.glob("*.example.yaml")
    }
    assert len(set(matrices.values())) > 1, "Per-model templates must encode per-model limits"


@pytest.mark.parametrize(
    "key,value",
    [
        ("model", "EMX"),
        ("python", "python3"),
        ("nebula_source", "../nebula"),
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
