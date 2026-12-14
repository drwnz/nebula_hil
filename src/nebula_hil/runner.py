"""Plan without hardware access; run only after explicit operator admission."""

import argparse
import fnmatch
import json
import os
import signal
import subprocess
import sys
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path

import yaml

from .catalog import cases
from .process import run, sensor_lock
from .profile import SETTINGS, Profile, positive, validate_setting
from .report import write
from .worker import interrupt_grace_s


def invoke(profile, directory, operation, *, timeout=None, **options):
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    request = directory / "request.json"
    request.write_text(json.dumps(dict(operation=operation, **options)))
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = str(profile.data["ros_domain_id"])
    # The zero-copy build is a distinct runtime contract, so the profile selects it
    # explicitly and the report records which one was actually accepted.
    env["ENABLE_AGNOCAST"] = "1" if profile.data.get("enable_agnocast") else "0"
    source = str(Path(__file__).resolve().parents[1])
    env["PYTHONPATH"] = source + os.pathsep + env.get("PYTHONPATH", "")
    command = [
        profile.data["python"],
        "-m",
        "nebula_hil.worker",
        str(profile.path),
        str(directory),
        str(request),
    ]
    run(
        command,
        directory / "worker.log",
        timeout or profile.limits["command_s"],
        env=env,
        cwd=directory,
        grace=interrupt_grace_s(profile.limits),
    )
    return json.loads((directory / "result.json").read_text())


def restorable(snapshot, case, profile):
    keys = list(SETTINGS) if case.operation == "active" else list(case.settings or {})
    if "horizontal_roi" in keys or "vertical_roi" in keys:
        keys = sorted(set(keys) | {"horizontal_roi", "vertical_roi"})
    original = {key: snapshot["config"].get(key) for key in keys}
    if any(value is None for value in original.values()):
        raise ValueError("Refusing mutation: original values are unavailable for restoration")
    for name, value in original.items():
        validate_setting(name, value, profile.data["model"])
    if case.operation == "active":
        # Active ROS setup always reissues network settings. Refuse any readdressing.
        params = profile.parameters
        expected = dict(
            sensor_ip=params["sensor_ip"],
            mask=params.get("netmask"),
            gateway=params.get("gateway"),
            destination_ip=params["host_ip"],
            data_port=params["udp_port"],
            message_port=params["udp_message_port"],
            status_port=params["udp_status_port"],
        )
        if any(
            value is None or snapshot["config"].get(key) != value for key, value in expected.items()
        ):
            raise ValueError(
                "Active setup may only reapply the exact existing network configuration"
            )
    return original


#: Operations that consume the packet capture ros.passive records.
CAPTURE_DEPENDENT = ("offline", "replay", "clock_replay", "download")


def blocked_reason(case, args, *, fatal, expired, baseline_ok, capture_ok):
    """Why this case cannot run, in precedence order; empty when it can run.

    The first match wins. A run that was interrupted or has passed its deadline
    says so, instead of naming a dependency the case never reached.
    """
    if fatal:
        return fatal
    if expired:
        return "Total run deadline reached"
    if admission := case.admission(args):
        return admission
    if case.control and not baseline_ok:
        return "Requires a successful ros.passive baseline in this run"
    if case.operation in CAPTURE_DEPENDENT and not capture_ok:
        return "Requires a successful ros.passive packet capture in this run"
    return ""


def selected_cases(profile, patterns, combinations=False):
    result = [
        case
        for case in cases(profile, combinations)
        if not patterns or any(fnmatch.fnmatchcase(case.name, p) for p in patterns)
    ]
    if not result:
        raise ValueError("Selection matches no test cases")
    return result


def execute(profile, args):
    selected = selected_cases(profile, args.select, args.combinations)
    if not args.execute:
        raise ValueError("Hardware execution requires --execute; use plan for a no-I/O preview")
    if args.allow_control or args.allow_external_faults:
        serial = profile.data.get("expected_serial", "")
        if not serial or args.confirm_serial != serial:
            raise ValueError(
                "Control/fault tests require expected_serial and matching --confirm-serial"
            )
    output = Path(args.output).resolve() / (
        datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ-") + uuid.uuid4().hex[:8]
    )
    output.mkdir(parents=True)
    (output / "profile.yaml").write_text(yaml.safe_dump(profile.data))
    metadata = dict(
        profile=str(profile.path),
        model=profile.data["model"],
        enable_agnocast=bool(profile.data.get("enable_agnocast")),
        started_utc=datetime.now(timezone.utc).isoformat(),
        scope="Only selected cases; not a proof of all internal function coverage",
        scope_build="Accepts one build; the other value of enable_agnocast is untested here",
        permissions={
            key: getattr(args, key)
            for key in ("allow_control", "allow_disruption", "allow_external_faults", "stress")
        },
        unautomated_acceptance=[
            "Calibrated physical geometry/target oracle",
            "Absolute PTP offset versus reference clock",
            "Persistent sensor readdressing",
            "Optical/electrical/thermal certification",
        ],
    )
    try:
        metadata["nebula_source_commit"] = subprocess.check_output(
            ["git", "--no-pager", "-C", profile.data["nebula_source"], "rev-parse", "HEAD"],
            text=True,
            timeout=5,
        ).strip()
    except (OSError, subprocess.SubprocessError):
        metadata["nebula_source_commit"] = "unavailable"
    results = []
    capture = output / "ros.passive" / "packets.cdr"
    capture_ok = False
    deadline = time.monotonic() + args.max_run_s
    fatal = ""
    baseline_ok = False
    # Names whatever escapes the per-case handling: identity checks, then the run itself.
    stage = "harness.preflight"
    with sensor_lock(profile.parameters["sensor_ip"]):
        try:
            identity = invoke(profile, output / "identity", "snapshot")
            metadata["identity"] = identity
            actual_serial = identity["device"].get("serial_number")
            expected_serial = profile.data.get("expected_serial")
            if expected_serial and actual_serial != expected_serial:
                raise RuntimeError(
                    f"Wrong sensor: expected serial {expected_serial!r}, got {actual_serial!r}"
                )
            stage = "harness.run"
            for case in selected:
                reason = blocked_reason(
                    case,
                    args,
                    fatal=fatal,
                    expired=time.monotonic() >= deadline,
                    baseline_ok=baseline_ok,
                    capture_ok=capture_ok,
                )
                # A case is failed until its operation returns; nothing is passed by default.
                row = dict(
                    name=case.name,
                    feature=case.feature,
                    status="blocked" if reason else "failed",
                    reason=reason or "Did not complete",
                )
                results.append(row)
                if reason:
                    write(output, results, metadata)
                    continue
                directory = output / case.name
                directory.mkdir()
                original = None
                expected_config = {}
                fault_started = False
                stream_started = False
                start = time.monotonic()
                try:
                    if case.control:
                        current = invoke(profile, directory / "before", "snapshot")
                        if current["device"].get("serial_number") != args.confirm_serial:
                            raise RuntimeError("Sensor identity changed before mutation")
                        expected_config = {
                            key: value
                            for key, value in current["config"].items()
                            if key not in ("errors", "udp_field_count") and value is not None
                        }
                        original = restorable(current, case, profile)
                        (directory / "restore-settings.json").write_text(
                            json.dumps(original, indent=2)
                        )
                    timeout = profile.limits["command_s"] * 4 + profile.limits["soak_s"]
                    timeout += profile.limits["restart_cycles"] * (
                        profile.limits["observe_s"] + profile.limits["discovery_s"] + 15
                    )
                    timeout += profile.limits["recovery_s"] * 3
                    fault_started = bool(case.fault)
                    stream_started = case.operation in ("stream_control", "reboot")
                    row["metrics"] = invoke(
                        profile,
                        directory,
                        case.operation,
                        timeout=min(timeout, max(1, deadline - time.monotonic())),
                        capture=str(capture),
                        settings=case.settings,
                        overrides=case.overrides,
                        fault=case.fault,
                    )
                    row.update(status="passed", reason="")
                except (Exception, KeyboardInterrupt) as error:
                    row.update(status="failed", reason=f"{type(error).__name__}: {error}")
                    if isinstance(error, KeyboardInterrupt):
                        fatal = "Operator interrupted the run"
                finally:
                    cleanup = []
                    if fault_started:
                        cleanup.append(("recover_fault", dict(fault=case.fault)))
                    if stream_started and row["status"] == "failed":
                        cleanup.append(
                            ("recover_stream", dict(expected_serial=args.confirm_serial))
                        )
                    if original:
                        cleanup.append(("restore", dict(settings=original)))
                    for operation, options in cleanup:
                        try:
                            invoke(
                                profile,
                                directory / operation,
                                operation,
                                expected_config=expected_config,
                                timeout=profile.limits["command_s"] * 4,
                                **options,
                            )
                        except BaseException as error:
                            row.update(
                                status="failed",
                                reason=row["reason"] + f"; RESTORATION FAILED: {error}",
                            )
                            fatal = (
                                "Restoration failed; operator recovery required before continuing"
                            )
                    row["duration_s"] = round(time.monotonic() - start, 3)
                    write(output, results, metadata)
                if case.operation == "live":
                    baseline_ok = row["status"] == "passed"
                    # A failed or partial capture must never become a dependency.
                    capture_ok = baseline_ok and capture.exists()
                print(f"{row['status'].upper():7} {case.name}: {row['reason']}", flush=True)
        except (Exception, KeyboardInterrupt) as error:
            results.append(
                dict(
                    name=stage,
                    status="failed",
                    reason=f"{type(error).__name__}: {error}",
                )
            )
        finally:
            report = write(output, results, metadata)
    print(f"Report: {output / 'report.json'}", flush=True)
    if report["counts"]["failed"]:
        return 1
    return 2 if args.require_all and report["counts"]["blocked"] else 0


def main(argv=None):
    parser = argparse.ArgumentParser(description="Opt-in Seyond hardware acceptance tests")
    parser.add_argument("action", choices=("plan", "doctor", "run"))
    parser.add_argument("--profile", required=True)
    parser.add_argument(
        "--select", action="append", default=[], help="Case-name glob; repeat to combine"
    )
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--allow-control", action="store_true")
    parser.add_argument("--allow-disruption", action="store_true")
    parser.add_argument("--allow-external-faults", action="store_true")
    parser.add_argument("--confirm-serial")
    parser.add_argument("--stress", action="store_true")
    parser.add_argument(
        "--combinations",
        action="store_true",
        help="Add the profile's Cartesian matrix (at most 256 combinations)",
    )
    parser.add_argument(
        "--require-all", action="store_true", help="Exit 2 if any selected coverage is blocked"
    )
    parser.add_argument("--max-run-s", type=float, default=7200)
    parser.add_argument("--output", default="artifacts")
    args = parser.parse_args(argv)
    previous = signal.getsignal(signal.SIGTERM)

    def interrupted(signum, frame):
        raise KeyboardInterrupt("SIGTERM")

    signal.signal(signal.SIGTERM, interrupted)
    try:
        positive(args.max_run_s, "max-run-s")
        profile = Profile.load(args.profile)
        if args.action == "plan":
            print(
                json.dumps(
                    [
                        case.to_dict() | {"blocked_reason": case.admission(args)}
                        for case in selected_cases(profile, args.select, args.combinations)
                    ],
                    indent=2,
                )
            )
            return 0
        if args.action == "doctor":
            directory = Path(args.output).resolve() / ("doctor-" + uuid.uuid4().hex[:8])
            print(json.dumps(invoke(profile, directory, "doctor"), indent=2))
            return 0
        return execute(profile, args)
    except (OSError, ValueError, RuntimeError) as error:
        print(str(error), file=sys.stderr)
        return 1
    finally:
        signal.signal(signal.SIGTERM, previous)
