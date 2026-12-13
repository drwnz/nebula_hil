import sys
from types import SimpleNamespace

import pytest

from nebula_hil import ros_probe, worker
from nebula_hil.catalog import cases


def test_driver_recovery_is_passive_but_disruptive(make_profile):
    case = next(case for case in cases(make_profile()) if case.name == "recovery.driver")
    assert case.disruptive and not case.control
    assert case.operation == "driver_recovery"


@pytest.mark.parametrize("success", [True, False])
def test_probe_recovery_requires_service_success_and_cleans_up(make_profile, monkeypatch, success):
    monkeypatch.setitem(
        sys.modules, "std_srvs.srv", SimpleNamespace(Trigger=SimpleNamespace(Request=object))
    )
    response = SimpleNamespace(success=success, message="receiver status")
    future = SimpleNamespace(done=lambda: True, result=lambda: response)
    client = SimpleNamespace(service_is_ready=lambda: True, call_async=lambda request: future)
    destroyed = []
    names = []
    probe = object.__new__(ros_probe.RosProbe)
    probe.node = SimpleNamespace(
        create_client=lambda kind, name: names.append(name) or client,
        destroy_client=destroyed.append,
    )
    probe.namespace = "/unique"
    probe.profile = make_profile()
    probe.process = SimpleNamespace(pid=42, poll=lambda: None)
    probe.counts = {"old": 99}

    def until(predicate, timeout):
        if not predicate():
            probe.counts.update(dict.fromkeys(ros_probe.TOPIC_LAYOUTS, 1))
        assert predicate()

    monkeypatch.setattr(probe, "until", until)
    monkeypatch.setattr(probe, "reset_measurement", probe.counts.clear)
    if success:
        assert probe.recover()["pid"] == 42
        assert "old" not in probe.counts
        assert set(probe.counts) == set(ros_probe.TOPIC_LAYOUTS)
    else:
        with pytest.raises(AssertionError, match="receiver status"):
            probe.recover()
    assert names == ["/unique/seyond_ros_wrapper/recover"]
    assert destroyed == [client]


def test_recovery_discovery_failure_cleans_up(make_profile, monkeypatch):
    monkeypatch.setitem(
        sys.modules, "std_srvs.srv", SimpleNamespace(Trigger=SimpleNamespace(Request=object))
    )
    destroyed = []
    client = SimpleNamespace(service_is_ready=lambda: False)
    probe = object.__new__(ros_probe.RosProbe)
    probe.node = SimpleNamespace(
        create_client=lambda *args: client, destroy_client=destroyed.append
    )
    probe.namespace = "/unique"
    probe.profile = make_profile()
    probe.process = SimpleNamespace(pid=42)

    def deadline(*args):
        raise AssertionError("deadline")

    monkeypatch.setattr(probe, "until", deadline)
    with pytest.raises(AssertionError, match="deadline"):
        probe.recover()
    assert destroyed == [client]


def test_worker_recovery_observes_all_outputs(make_profile, tmp_path, monkeypatch):
    calls = []

    class Probe:
        counts = dict.fromkeys(ros_probe.TOPIC_LAYOUTS, 3)
        # The real predicate, so the stub still proves every topic is awaited.
        publishing_all = ros_probe.RosProbe.publishing_all

        def __init__(self, *args):
            pass

        def __enter__(self):
            return self

        def __exit__(self, *args):
            pass

        def until(self, predicate, timeout):
            assert predicate()

        def recover(self):
            calls.append("recover")
            return {"pid": 42}

        def spin(self, seconds):
            calls.append("observe")

        def assert_stream(self):
            calls.append("validate")

        def metrics(self):
            return {"counts": self.counts}

        def assert_effects(self):
            return {"unproven": ["reflectance_mode"]}

    monkeypatch.setattr(ros_probe, "RosProbe", Probe)
    result = worker.execute(make_profile(), tmp_path, {"operation": "driver_recovery"})
    assert result["recovery"] == {"pid": 42}
    assert calls == ["recover", "observe", "validate"]
