import subprocess
import sys
from pathlib import Path

import pytest

from nebula_hil.process import CommandError, run, sensor_lock


def test_commands_and_nonzero(tmp_path):
    log = tmp_path / "log"
    run([sys.executable, "-c", "print('worked')"], log, 2)
    assert "worked" in log.read_text()
    with pytest.raises(CommandError, match="exited 4"):
        run([sys.executable, "-c", "raise SystemExit(4)"], log, 2)


def test_timeout(tmp_path):
    with pytest.raises(subprocess.TimeoutExpired):
        run([sys.executable, "-c", "import time; time.sleep(60)"], tmp_path / "log", 0.1)


def test_lock(monkeypatch, tmp_path):
    monkeypatch.setattr(Path, "home", lambda: tmp_path)
    with sensor_lock("test"):
        with pytest.raises(RuntimeError, match="owns"), sensor_lock("test"):
            pass
        with sensor_lock("other"):
            pass
    with sensor_lock("test"):
        pass
