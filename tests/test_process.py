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


def test_run_timeout_uses_group_shutdown(tmp_path, monkeypatch):
    from nebula_hil import process

    original = process.stop
    calls = []

    def stop(child, timeout=10, group=False):
        calls.append(group)
        try:
            assert group, "The production timeout path must stop the process group"
        finally:
            original(child, timeout=0.2, group=True)

    monkeypatch.setattr(process, "stop", stop)
    with pytest.raises(subprocess.TimeoutExpired):
        process.run(
            [
                sys.executable,
                "-c",
                "import signal,time;signal.signal(signal.SIGINT,signal.SIG_IGN);time.sleep(60)",
            ],
            tmp_path / "timeout.log",
            0.3,
        )
    assert calls == [True]


def test_lock(monkeypatch, tmp_path):
    monkeypatch.setattr(Path, "home", lambda: tmp_path)
    with sensor_lock("test"):
        with pytest.raises(RuntimeError, match="owns"), sensor_lock("test"):
            pass
        with sensor_lock("other"):
            pass
    with sensor_lock("test"):
        pass


def test_group_stop_reaps_grandchildren(tmp_path):
    import os
    import signal
    import subprocess
    import time

    from nebula_hil.process import stop

    marker = tmp_path / "child.pid"
    script = (
        "import os,subprocess,sys,time;"
        f"c=subprocess.Popen([sys.executable,'-c','import time;time.sleep(60)']);"
        f"open({str(marker)!r},'w').write(str(c.pid));"
        "time.sleep(60)"
    )
    # A parent that ignores SIGINT, exactly like a wedged `ros2 launch`.
    parent = subprocess.Popen(
        [
            "python3",
            "-c",
            "import signal;signal.signal(signal.SIGINT,signal.SIG_IGN);exec(%r)" % script,
        ],
        start_new_session=True,
    )
    deadline = time.monotonic() + 10
    while not marker.exists() and time.monotonic() < deadline:
        time.sleep(0.05)
    child = int(marker.read_text())

    stop(parent, timeout=1, group=True)

    for _ in range(100):
        try:
            os.kill(child, 0)
        except ProcessLookupError:
            break
        time.sleep(0.05)
    else:
        os.kill(child, signal.SIGKILL)
        raise AssertionError("Grandchild survived the group stop and would hold the UDP port")
