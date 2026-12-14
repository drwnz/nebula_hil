import json
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace

import pytest

from nebula_hil import runner
from nebula_hil.catalog import Case
from nebula_hil.report import write
from nebula_hil.worker import assert_settings, setting_args


def arguments(tmp_path, **overrides):
    values = dict(
        select=["ros.passive", "config.return_mode.Single"],
        execute=True,
        allow_control=True,
        allow_disruption=True,
        allow_external_faults=False,
        confirm_serial="SERIAL",
        stress=False,
        require_all=True,
        max_run_s=100,
        output=str(tmp_path / "out"),
        combinations=False,
    )
    return SimpleNamespace(**(values | overrides))


def fake_snapshot(profile):
    params = profile.parameters
    return dict(
        device=dict(serial_number="SERIAL"),
        config={
            key: params.get(key)
            for key in (
                "return_mode",
                "reflectance_mode",
                "time_sync",
                "frame_rate",
                "horizontal_roi",
                "vertical_roi",
            )
        },
    )


def test_execute_needs_explicit_permission(make_profile, tmp_path):
    with pytest.raises(ValueError, match="--execute"):
        runner.execute(make_profile(), arguments(tmp_path, execute=False))


def test_serial_guard_before_io(make_profile, tmp_path, monkeypatch):
    monkeypatch.setattr(runner, "invoke", lambda *a, **k: pytest.fail("Must not contact device"))
    with pytest.raises(ValueError, match="confirm-serial"):
        runner.execute(make_profile(), arguments(tmp_path, confirm_serial="WRONG"))


@pytest.mark.parametrize("fail_restore", [False, True])
def test_failure_restores_and_reports(
    make_profile, profile_data, tmp_path, monkeypatch, fail_restore
):
    profile_data["expected_serial"] = "SERIAL"
    profile = make_profile(profile_data)
    calls = []

    def invoke(p, directory, operation, **options):
        calls.append(operation)
        if operation == "snapshot":
            return fake_snapshot(p)
        if operation == "configure":
            raise RuntimeError("simulated sensor rejection")
        if operation == "restore" and fail_restore:
            raise RuntimeError("simulated restore failure")
        return {}

    monkeypatch.setattr(runner, "invoke", invoke)
    monkeypatch.setattr(runner.subprocess, "check_output", lambda *a, **k: "commit")
    assert runner.execute(profile, arguments(tmp_path)) == 1
    assert calls[-1] == "restore"
    report = json.loads(next((tmp_path / "out").glob("*/report.json")).read_text())
    assert report["acceptance"] == "failed"
    assert ("RESTORATION FAILED" in report["cases"][-1]["reason"]) == fail_restore


def test_no_mutation_without_baseline(make_profile, profile_data, tmp_path, monkeypatch):
    profile_data["expected_serial"] = "SERIAL"
    calls = []

    def invoke(p, directory, operation, **options):
        calls.append(operation)
        return fake_snapshot(p)

    monkeypatch.setattr(runner, "invoke", invoke)
    monkeypatch.setattr(runner.subprocess, "check_output", lambda *a, **k: "commit")
    assert runner.execute(make_profile(profile_data), arguments(tmp_path, select=["config.*"])) == 2
    assert calls == ["snapshot"]


def test_restore_missing_value_refuses(make_profile):
    case = Case("x", "configure", "x", settings={"return_mode": "Dual"})
    with pytest.raises(ValueError, match="unavailable"):
        runner.restorable({"config": {}}, case, make_profile())


@pytest.mark.parametrize("value", ["UnrecognizedFirmwareMode", None])
def test_unrestorable_mode_refused_before_mutation(make_profile, value):
    case = Case("x", "configure", "x", settings={"return_mode": "Dual"})
    with pytest.raises(ValueError):
        runner.restorable({"config": {"return_mode": value}}, case, make_profile())


def test_nan_readback_cannot_pass():
    with pytest.raises(AssertionError):
        assert_settings({"frame_rate": float("nan")}, {"frame_rate": 10})


@pytest.mark.parametrize(
    "settings,original",
    [
        ({"frame_rate": 10.0}, {"frame_rate": 15.0}),
        ({"time_sync": "PTP"}, {"time_sync": "GPS"}),
        ({"horizontal_roi": 0.0}, {"horizontal_roi": 0.0, "vertical_roi": 7.0}),
    ],
)
def test_model_specific_unrestorable_original_refuses_mutation(make_profile, settings, original):
    case = Case("x", "configure", "x", settings=settings)
    with pytest.raises(ValueError):
        runner.restorable({"config": original}, case, make_profile())


def test_roi_restores_pair(make_profile):
    case = Case("x", "configure", "x", settings={"horizontal_roi": 0})
    snap = {"config": dict(horizontal_roi=1, vertical_roi=2)}
    assert runner.restorable(snap, case, make_profile()) == snap["config"]


def test_active_refuses_readdressing(make_profile):
    profile = make_profile()
    snap = fake_snapshot(profile)
    snap["config"]["frame_rate"] = 10
    snap["config"].update(horizontal_roi=0.0, vertical_roi=0.0)
    with pytest.raises(ValueError, match="network"):
        runner.restorable(snap, Case("x", "active", "x"), profile)


def test_settings_and_numeric_readback():
    assert_settings(
        {"frame_rate": 10.000001, "return_mode": "Dual"}, {"frame_rate": 10, "return_mode": "Dual"}
    )
    with pytest.raises(AssertionError):
        assert_settings({"return_mode": "Single"}, {"return_mode": "Dual"})
    assert setting_args({"return_mode": "Dual"}) == ["--return-mode", "Dual"]
    with pytest.raises(ValueError):
        setting_args({"sensor_ip": "192.0.2.1"})


def test_report_partial_not_pass(tmp_path):
    result = write(tmp_path, [dict(name="power", status="blocked", reason="No PDU")], {})
    assert result["acceptance"] == "partial"
    assert ET.parse(tmp_path / "junit.xml").getroot().get("skipped") == "1"


def test_plan_no_io(make_profile, monkeypatch, capsys):
    profile = make_profile()
    monkeypatch.setattr(runner, "invoke", lambda *a, **k: pytest.fail("No hardware in plan"))
    assert runner.main(["plan", "--profile", str(profile.path)]) == 0
    assert json.loads(capsys.readouterr().out)[0]["name"] == "cli.readback"


def test_parent_recovers_failed_fault_worker(make_profile, profile_data, tmp_path, monkeypatch):
    profile_data["expected_serial"] = "SERIAL"
    profile_data["faults"] = {"link": {"down": ["/bin/true"], "up": ["/bin/true"]}}
    calls = []

    def invoke(p, directory, operation, **options):
        calls.append(operation)
        if operation == "snapshot":
            return fake_snapshot(p)
        if operation == "fault":
            raise RuntimeError("Worker died while link was down")
        if operation == "recover_fault":
            assert options["expected_config"]["return_mode"] == "Single"
        return {}

    monkeypatch.setattr(runner, "invoke", invoke)
    monkeypatch.setattr(runner.subprocess, "check_output", lambda *a, **k: "commit")
    args = arguments(tmp_path, select=["ros.passive", "fault.link"], allow_external_faults=True)
    assert runner.execute(make_profile(profile_data), args) == 1
    assert calls[-1] == "recover_fault"


@pytest.mark.parametrize("operation", ["stream_control", "reboot"])
@pytest.mark.parametrize("recovered", [True, False])
def test_parent_recovers_killed_internal_disruption(
    make_profile, profile_data, tmp_path, monkeypatch, operation, recovered
):
    profile_data["expected_serial"] = "SERIAL"
    calls = []

    def invoke(profile, directory, action, **options):
        calls.append(action)
        if action == "snapshot":
            return fake_snapshot(profile)
        if action == operation:
            raise RuntimeError("worker killed after stopping sensor")
        if action == "recover_stream":
            assert options["expected_serial"] == "SERIAL"
            assert options["expected_config"]["return_mode"] == "Single"
            if not recovered:
                raise RuntimeError("stream did not resume")
        return {}

    monkeypatch.setattr(runner, "invoke", invoke)
    monkeypatch.setattr(runner.subprocess, "check_output", lambda *args, **kwargs: "commit")
    args = arguments(tmp_path, select=["ros.passive", "recovery.*", "config.return_mode.Single"])
    assert runner.execute(make_profile(profile_data), args) == 1
    assert "recover_stream" in calls
    assert ("configure" in calls) == recovered


def test_doctor_no_execute_flag(make_profile, tmp_path, monkeypatch, capsys):
    profile = make_profile()
    calls = []
    monkeypatch.setattr(runner, "invoke", lambda p, d, op: calls.append(op) or {"ready": True})
    assert (
        runner.main(
            ["doctor", "--profile", str(profile.path), "--output", str(tmp_path / "artifacts")]
        )
        == 0
    )
    assert calls == ["doctor"]


@pytest.mark.parametrize("enabled,expected", [(False, "0"), (True, "1")])
def test_agnocast_build_selected_by_profile(
    make_profile, profile_data, tmp_path, monkeypatch, enabled, expected
):
    profile_data["enable_agnocast"] = enabled
    profile = make_profile(profile_data)
    captured = {}

    def run(argv, log, timeout, *, env=None, cwd=None, grace=None):
        captured["env"] = env
        (Path(cwd) / "result.json").write_text("{}")

    monkeypatch.setattr(runner, "run", run)
    runner.invoke(profile, tmp_path / "case", "live")
    assert captured["env"]["ENABLE_AGNOCAST"] == expected


def test_report_records_the_accepted_build(make_profile, profile_data, tmp_path, monkeypatch):
    profile_data["expected_serial"] = "SERIAL"
    profile_data["enable_agnocast"] = True
    monkeypatch.setattr(runner, "invoke", lambda p, d, op, **o: fake_snapshot(p))
    monkeypatch.setattr(runner.subprocess, "check_output", lambda *a, **k: "commit")
    runner.execute(make_profile(profile_data), arguments(tmp_path, select=["ros.passive"]))
    report = json.loads(next((tmp_path / "out").glob("*/report.json")).read_text())
    assert report["metadata"]["enable_agnocast"] is True


def test_report_separates_proved_settings_from_merely_accepted_ones(tmp_path):
    results = [
        {
            "name": "config.return_mode.Single",
            "status": "passed",
            "metrics": {
                "effects": {
                    "proven": {"return_mode": "Every point is a single strongest return"},
                    "unproven": {"frame_rate": "Profile leaves the sensor's frame rate unchanged"},
                }
            },
        },
        {
            "name": "config.return_mode.Dual",
            "status": "passed",
            "metrics": {
                "effects": {
                    "proven": {},
                    "unproven": {"return_mode": "Only first returns in this scene"},
                }
            },
        },
        {"name": "cli.readback", "status": "passed", "metrics": {}},
        {"name": "fault.link", "status": "blocked", "reason": "no hooks"},
    ]
    report = write(tmp_path, results, {"model": "FalconK"})
    coverage = report["functional_coverage"]
    assert coverage["proven"]["return_mode"] == {
        "Every point is a single strongest return": ["config.return_mode.Single"]
    }
    # The same setting is proved by one case and unproven by another; both show.
    assert coverage["unproven"]["return_mode"] == {
        "Only first returns in this scene": ["config.return_mode.Dual"]
    }
    assert "frame_rate" in coverage["unproven"] and "frame_rate" not in coverage["proven"]


def test_report_coverage_is_empty_without_any_measured_effects(tmp_path):
    report = write(tmp_path, [{"name": "cli.readback", "status": "passed"}], {})
    assert report["functional_coverage"] == {"proven": {}, "unproven": {}}


def test_blocked_reason_reports_the_run_ending_first(tmp_path):
    """An interrupted or expired run says so, not what the case still needed."""
    args = arguments(tmp_path, allow_control=False)
    control = Case("config.x", "configure", "x", control=True)
    replay = Case("ros.replay", "replay", "x")
    ready = dict(fatal="", expired=False, baseline_ok=True, capture_ok=True)

    assert runner.blocked_reason(control, args, **ready | {"fatal": "Operator interrupted"}) == (
        "Operator interrupted"
    )
    assert runner.blocked_reason(control, args, **ready | {"expired": True}) == (
        "Total run deadline reached"
    )
    # With the run still live, the case's own admission is what blocks it.
    assert runner.blocked_reason(control, args, **ready) == "requires --allow-control"
    assert runner.blocked_reason(replay, args, **ready) == ""
    assert "packet capture" in runner.blocked_reason(replay, args, **ready | {"capture_ok": False})
    assert "baseline" in runner.blocked_reason(
        control, arguments(tmp_path), **ready | {"baseline_ok": False}
    )


def test_a_failed_baseline_blocks_the_cases_that_depend_on_it(
    make_profile, profile_data, tmp_path, monkeypatch
):
    """A capture that was never completed must not be offered to later cases."""
    profile_data["matrix"] = {"return_mode": ["Single"]}
    profile_data["expected_serial"] = "SERIAL"
    monkeypatch.setattr(
        runner,
        "invoke",
        lambda profile, directory, operation, **options: (
            fake_snapshot(profile)
            if operation == "snapshot"
            else (_ for _ in ()).throw(RuntimeError("no stream"))
        ),
    )
    args = arguments(
        tmp_path,
        select=["ros.passive", "ros.replay"],
        require_all=False,
        allow_control=False,
    )
    runner.execute(make_profile(profile_data), args)
    report = json.loads(next(Path(args.output).rglob("report.json")).read_text())
    cases = {item["name"]: item for item in report["cases"]}
    assert cases["ros.passive"]["status"] == "failed"
    assert cases["ros.replay"]["status"] == "blocked"
    assert "packet capture" in cases["ros.replay"]["reason"]


def test_worker_interrupt_grace_outlasts_its_nested_cleanup(make_profile, tmp_path, monkeypatch):
    """SIGTERM must not reach a worker still stopping its driver or restoring a fault."""
    from nebula_hil.process import STOP_S
    from nebula_hil.ros_probe import CLOSE_S

    profile = make_profile()
    captured = {}

    def run(argv, log, timeout, *, env=None, cwd=None, grace=None):
        captured["grace"] = grace
        (Path(cwd) / "result.json").write_text("{}")

    monkeypatch.setattr(runner, "run", run)
    runner.invoke(profile, tmp_path / "case", "fault")
    # Interrupted hook, restore hook that times out, then the driver's own session.
    worst = STOP_S + profile.limits["command_s"] + STOP_S + CLOSE_S
    assert captured["grace"] > worst


def run_config_cases(make_profile, profile_data, tmp_path, monkeypatch, invoke, via_main=False):
    profile_data["expected_serial"] = "SERIAL"
    monkeypatch.setattr(runner, "invoke", invoke)
    monkeypatch.setattr(runner.subprocess, "check_output", lambda *a, **k: "commit")
    monkeypatch.setattr(Path, "home", lambda: tmp_path)
    profile = make_profile(profile_data)
    select = ["ros.passive", "config.return_mode.*"]
    if via_main:
        argv = ["run", "--profile", str(profile.path), "--execute", "--allow-control"]
        argv += ["--allow-disruption"]
        argv += ["--confirm-serial", "SERIAL", "--output", str(tmp_path / "out")]
        for pattern in select:
            argv += ["--select", pattern]
        code = runner.main(argv)
    else:
        code = runner.execute(profile, arguments(tmp_path, select=select))
    report = json.loads(next((tmp_path / "out").glob("*/report.json")).read_text())
    return code, {item["name"]: item for item in report["cases"]}


@pytest.mark.parametrize("via_main", [False, True], ids=["KeyboardInterrupt", "SIGTERM"])
def test_interrupted_mutation_still_restores_and_blocks_the_rest(
    make_profile, profile_data, tmp_path, monkeypatch, via_main
):
    import os
    import signal

    calls = []

    def invoke(profile, directory, operation, **options):
        calls.append(operation)
        if operation == "configure":
            if via_main:
                # runner.main turns SIGTERM into the same interrupt as Ctrl-C.
                os.kill(os.getpid(), signal.SIGTERM)
            raise KeyboardInterrupt
        if operation == "snapshot":
            return fake_snapshot(profile)
        return {}

    code, cases = run_config_cases(
        make_profile, profile_data, tmp_path, monkeypatch, invoke, via_main
    )
    assert code == 1
    assert calls.count("configure") == 1
    assert calls[calls.index("configure") + 1] == "restore"
    assert cases["config.return_mode.Single"]["status"] == "failed"
    for name in ("config.return_mode.Dual", "config.return_mode.StrongestFurthest"):
        assert cases[name]["status"] == "blocked"
        assert cases[name]["reason"] == "Operator interrupted the run"


def test_restore_failure_is_fatal_for_every_later_admitted_case(
    make_profile, profile_data, tmp_path, monkeypatch
):
    calls = []

    def invoke(profile, directory, operation, **options):
        calls.append(operation)
        if operation == "restore":
            raise RuntimeError("sensor refused the original return mode")
        if operation == "snapshot":
            return fake_snapshot(profile)
        return {}

    code, cases = run_config_cases(make_profile, profile_data, tmp_path, monkeypatch, invoke)
    assert code == 1
    # The configure itself succeeded; the failed restore alone must fail the case.
    single = cases["config.return_mode.Single"]
    assert single["status"] == "failed"
    assert "RESTORATION FAILED" in single["reason"]
    assert calls.count("configure") == 1
    for name in ("config.return_mode.Dual", "config.return_mode.StrongestFurthest"):
        assert cases[name]["status"] == "blocked"
        assert "Restoration failed" in cases[name]["reason"]


def test_a_case_that_never_returns_is_not_reported_passed(
    make_profile, profile_data, tmp_path, monkeypatch
):
    calls = []

    def invoke(profile, directory, operation, **options):
        calls.append(operation)
        if operation == "configure":
            raise SystemExit("worker torn down")
        if operation == "snapshot":
            return fake_snapshot(profile)
        return {}

    with pytest.raises(SystemExit):
        run_config_cases(make_profile, profile_data, tmp_path, monkeypatch, invoke)
    report = json.loads(next((tmp_path / "out").glob("*/report.json")).read_text())
    single = next(c for c in report["cases"] if c["name"] == "config.return_mode.Single")
    assert single["status"] == "failed"
    assert calls[-1] == "restore"


@pytest.mark.parametrize("stage", ["harness.preflight", "harness.run"])
def test_harness_errors_are_labelled_by_the_stage_they_escaped(
    make_profile, profile_data, tmp_path, monkeypatch, stage
):
    profile_data["expected_serial"] = "SERIAL"
    reports = []

    def write(directory, results, metadata):
        reports.append([dict(item) for item in results])
        if stage == "harness.run" and len(reports) == 1:
            raise OSError("disk full")  # Escapes the case loop after the case ran.
        return {"counts": {"failed": 1, "blocked": 0}}

    def invoke(profile, directory, operation, **options):
        if stage == "harness.preflight":
            raise RuntimeError("no answer")
        return fake_snapshot(profile)

    monkeypatch.setattr(runner, "invoke", invoke)
    monkeypatch.setattr(runner, "write", write)
    monkeypatch.setattr(runner.subprocess, "check_output", lambda *a, **k: "commit")
    args = arguments(tmp_path, select=["ros.passive"], allow_control=False)
    assert runner.execute(make_profile(profile_data), args) == 1
    assert reports[-1][-1]["name"] == stage
