"""Bounded subprocesses, cooperative shutdown, and exclusive sensor ownership."""

import fcntl
import hashlib
import os
import signal
import subprocess
from contextlib import contextmanager
from pathlib import Path


class CommandError(RuntimeError):
    pass


#: Default wait after SIGINT, then after SIGTERM, before escalating.
INTERRUPT_S = 10
TERMINATE_S = 2
#: Longest one stop() can take with the default interrupt grace period.
STOP_S = INTERRUPT_S + TERMINATE_S


def stop(process, timeout=INTERRUPT_S, group=False):
    def send(sig):
        try:
            if group:
                os.killpg(process.pid, sig)
            elif process.poll() is None:
                process.send_signal(sig)
        except ProcessLookupError:
            pass

    try:
        send(signal.SIGINT)
        try:
            process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            send(signal.SIGTERM)
            try:
                process.wait(timeout=TERMINATE_S)
            except subprocess.TimeoutExpired:
                send(signal.SIGKILL)
                process.wait()
    finally:
        if group:
            # Reap descendants even when their parent exited before the deadline,
            # or when a second interrupt cut this wait short.
            send(signal.SIGKILL)


def run(argv, log, timeout, *, env=None, cwd=None, grace=INTERRUPT_S):
    """Run to completion; on timeout or interrupt allow `grace` seconds of cleanup."""
    log = Path(log)
    with log.open("ab") as output:
        process = subprocess.Popen(
            argv,
            stdout=output,
            stderr=subprocess.STDOUT,
            stdin=subprocess.DEVNULL,
            env=env,
            cwd=cwd,
            start_new_session=True,
        )
        try:
            code = process.wait(timeout=timeout)
        except BaseException:
            stop(process, timeout=grace, group=True)
            raise
        finally:
            # Commands must not leave background grandchildren behind.
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
    if code:
        raise CommandError(f"Command exited {code}; see {log}")


@contextmanager
def sensor_lock(identity):
    root = Path.home() / ".cache" / "nebula-hil" / "locks"
    root.mkdir(parents=True, exist_ok=True, mode=0o700)
    name = hashlib.sha256(identity.encode()).hexdigest() + ".lock"
    fd = os.open(root / name, os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
    try:
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise RuntimeError("Another local HIL process owns this sensor") from error
        yield
    finally:
        os.close(fd)
