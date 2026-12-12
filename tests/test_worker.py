import pytest

from nebula_hil import worker


def test_cli_real_argv_no_shell(make_profile, tmp_path, monkeypatch):
    calls = []
    monkeypatch.setattr(worker, "run", lambda *a, **k: calls.append((a, k)))
    profile = make_profile()
    worker.cli(profile, tmp_path, ["--return-mode", "Dual"])
    argv = calls[0][0][0]
    assert argv[-2:] == ["--return-mode", "Dual"]
    assert argv[0] == "/usr/bin/python3"
    assert "shell" not in calls[0][1]


@pytest.mark.parametrize("operation", ["configure", "restore"])
def test_configuration_verified_before_stream(make_profile, tmp_path, monkeypatch, operation):
    calls = []
    monkeypatch.setattr(worker, "cli", lambda *a: calls.append("cli"))
    monkeypatch.setattr(worker, "snapshot", lambda p: {"config": {"return_mode": "Dual"}})
    monkeypatch.setattr(worker, "observe", lambda *a, **k: calls.append("ros") or {"clouds": 3})
    result = worker.execute(
        make_profile(), tmp_path, {"operation": operation, "settings": {"return_mode": "Dual"}}
    )
    assert result["clouds"] == 3
    assert calls == ["cli", "ros"]


def test_configuration_rejection_never_observes(make_profile, tmp_path, monkeypatch):
    monkeypatch.setattr(worker, "cli", lambda *a: None)
    monkeypatch.setattr(worker, "snapshot", lambda p: {"config": {"return_mode": "Single"}})
    monkeypatch.setattr(worker, "observe", lambda *a, **k: pytest.fail("Readback must match first"))
    with pytest.raises(AssertionError):
        worker.execute(
            make_profile(),
            tmp_path,
            {"operation": "configure", "settings": {"return_mode": "Dual"}},
        )


def test_readback_checks_identity(make_profile, tmp_path, monkeypatch):
    monkeypatch.setattr(worker, "cli", lambda *a: None)
    monkeypatch.setattr(worker, "snapshot", lambda p: {"device": {"model": "FalconK"}})
    with pytest.raises(AssertionError, match="incomplete"):
        worker.execute(make_profile(), tmp_path, {"operation": "readback"})


def test_restart_cycles(make_profile, tmp_path, monkeypatch):
    monkeypatch.setattr(worker, "observe", lambda *a, **k: {"clouds": 3})
    result = worker.execute(make_profile(), tmp_path, {"operation": "restart"})
    assert len(result["cycles"]) == 5


def test_download_exit_code_not_sufficient(make_profile, tmp_path, monkeypatch):
    monkeypatch.setattr(worker, "cli", lambda *a: None)
    with pytest.raises(AssertionError, match="no nonempty"):
        worker.execute(make_profile(), tmp_path, {"operation": "download"})


def test_offline_compares_every_partition(make_profile, tmp_path, monkeypatch):
    calls = []

    def decode(*a, **options):
        calls.append(options)
        return ["hash"]

    monkeypatch.setattr(worker, "decode", decode)
    result = worker.execute(make_profile(), tmp_path, {"operation": "offline", "capture": "file"})
    assert len(calls) == 7 and result["partitions"] == 6


def test_offline_mismatch_detected(make_profile, tmp_path, monkeypatch):
    monkeypatch.setattr(worker, "decode", lambda *a, **k: [k.get("batch_size", 99)])
    with pytest.raises(AssertionError, match="mismatch"):
        worker.execute(make_profile(), tmp_path, {"operation": "offline", "capture": "file"})


def test_bad_operation(make_profile, tmp_path):
    with pytest.raises(ValueError):
        worker.execute(make_profile(), tmp_path, {"operation": "not-a-real-operation"})


def test_fault_up_runs_if_down_fails(make_profile, profile_data, tmp_path, monkeypatch):
    from nebula_hil import ros_probe

    profile_data["faults"] = {"link": {"down": ["/bin/false"], "up": ["/bin/true"]}}

    class FakeProbe:
        counts = {"seyond_points": 10}

        def __init__(self, *args, **kwargs):
            pass

        def __enter__(self):
            return self

        def __exit__(self, *args):
            pass

        def until(self, predicate, timeout):
            assert predicate()

    calls = []

    def run(argv, *args, **kwargs):
        calls.append(argv)
        if argv == ["/bin/false"]:
            raise RuntimeError("Injected down-command failure")

    monkeypatch.setattr(ros_probe, "RosProbe", FakeProbe)
    monkeypatch.setattr(worker, "run", run)
    with pytest.raises(RuntimeError, match="Injected"):
        worker.fault(make_profile(profile_data), tmp_path, "link")
    assert calls == [["/bin/false"], ["/bin/true"]]


def test_emergency_recovery_checks_readback(make_profile, profile_data, tmp_path, monkeypatch):
    profile_data["faults"] = {"link": {"down": ["/bin/true"], "up": ["/bin/true"]}}
    monkeypatch.setattr(worker, "run", lambda *a, **k: None)
    monkeypatch.setattr(worker, "observe", lambda *a, **k: {"clouds": 10})
    monkeypatch.setattr(worker, "snapshot", lambda p: {"config": {"return_mode": "Single"}})
    with pytest.raises(AssertionError):
        worker.execute(
            make_profile(profile_data),
            tmp_path,
            {
                "operation": "recover_fault",
                "fault": "link",
                "expected_config": {"return_mode": "Dual"},
            },
        )


def test_receive_variant_passes_parameter_overrides(make_profile, tmp_path, monkeypatch):
    seen = []
    monkeypatch.setattr(worker, "observe", lambda p, d, params: seen.append(params) or {"ok": 1})
    result = worker.execute(
        make_profile(),
        tmp_path,
        {"operation": "receive", "overrides": {"multicast_ip": "239.192.0.10"}},
    )
    assert result == {"ok": 1} and seen == [{"multicast_ip": "239.192.0.10"}]


def test_receive_variant_without_overrides_is_plain_observation(
    make_profile, tmp_path, monkeypatch
):
    seen = []
    monkeypatch.setattr(worker, "observe", lambda p, d, params: seen.append(params) or {})
    worker.execute(make_profile(), tmp_path, {"operation": "receive"})
    assert seen == [{}]
