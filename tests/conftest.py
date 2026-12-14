import sys
from pathlib import Path

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))


@pytest.fixture(autouse=True)
def nebula_source(monkeypatch):
    """Committed profiles take the Nebula checkout from the environment."""
    monkeypatch.setenv("NEBULA_SOURCE", "/opt/nebula-under-test")
    return "/opt/nebula-under-test"


@pytest.fixture
def profile_data():
    path = Path(__file__).resolve().parents[1] / "profiles/FalconK.example.yaml"
    return yaml.safe_load(path.read_text())


@pytest.fixture
def make_profile(tmp_path, profile_data):
    from nebula_hil.profile import Profile

    def make(data=None):
        path = tmp_path / "profile.yaml"
        path.write_text(yaml.safe_dump(data or profile_data))
        return Profile.load(path)

    return make
