# Nebula Hardware Acceptance Tests

Local, opt-in hardware testing for the **Seyond stack**: FalconK, RobinW,
RobinE1X, and HummingbirdD1. This is a separate Git repository; it does not alter
Nebula, its branches, or the prepared PRs. No GitHub repository or remote is created.

## Scope

The primary acceptance surface is the actual ROS driver. Tests also invoke the
real configuration CLI and native Python bindings. Reports distinguish failed,
passed, and blocked coverage. Hardware must already be wired, safely powered,
calibrated, and streaming to the test host before the passive baseline can pass.

| Surface | Automated acceptance |
| ------- | -------------------- |
| CLI | Device/firmware/config/status readback; each configured return/reflectance/time/rate/ROI setting; calibration downloads |
| ROS | Shipped launch file and direct executable; all three cloud topics; layout/finite coordinates/frame/timestamp; packets; diagnostic counters; rate/gap/RSS budgets |
| Offline Python | Real recorded packets; objects and CDR; partition invariance; reset; unsupported input rejection; native output contracts |
| ROS/Python parity | Identical captured stream into topic-replay ROS and Python; ordered metadata/field-data hashes, excluding padding only |
| Recovery | Repeated driver restarts, late cloud subscription, link interruption, power cycle, passive operation without the control plane |
| PTP | Config/readback and observable packet lock loss/reacquisition using a lab grandmaster hook |
| Stress | Configurable soak, all outputs subscribed, packet recording, memory/rate/gap ceilings, repeated restart cycles, opt-in Cartesian configuration matrix |

Exhaustive **observable feature acceptance** is the goal, not a false claim of
testing every internal C++ function or every possible packet. Continue to run
Nebula's mandatory unit/malformed-input/SDK-geometry tests as well. Physical
geometry accuracy, absolute PTP offset against a calibrated reference, sensor
readdressing, and environmental/optical/electrical certification need additional
lab-specific oracles. These are explicitly listed in every report; a passing
selected subset is not full device certification. See [Design](docs/design.md).
Use the [bench checklist](docs/acceptance-checklist.md) when approving a device and
firmware combination, including independent echo/geometry/timing/network oracles.

## Install and Prepare

Use the final native stack branch `feat/seyond-python`. Build both the ROS driver
and Python adapters, then source the built installation and ROS distro. For the
current local validation installation:

```bash
source /opt/ros/humble/setup.bash
source /home/drwnz/nebula_dev/PR_summaries/validation-20261212/install-seyond/setup.bash
cd /home/drwnz/nebula_dev/nebula_hil
export PYTHONPATH="$PWD/src:${PYTHONPATH:-}"
```

The runner needs Python 3.10+ and PyYAML. For an installed command, use a virtual
environment and `pip install -e '.[test,dev]'`. The profile's `python` **must** be the
interpreter compatible with the sourced ROS/binding ABI (on Humble, normally
`/usr/bin/python3`), not an unrelated virtualenv Python version. The worker receives
the framework source path automatically. The installed Nebula CLI also needs its
own dependencies (including Rich); a successful import of this framework is not
proof of a complete ROS installation.

Copy the matching `profiles/<Model>.example.yaml` to `profiles/local-<device>.yaml`.
Set the physical addresses, UDP ports, exact serial, calibration file, dedicated
ROS domain, and acceptance budgets. Templates intentionally use non-routable
documentation addresses. Review **every matrix value** against device firmware;
example values are driver-supported candidates, not measured capabilities.

The baseline parameters must match the already configured sensor. Passive mode
does not start a stopped device or download calibration. Compact packets require
an existing local model-matching angle table. Keep the host/NIC free of competing
drivers or other consumers of the same UDP port.

## Preview Without Contacting Hardware

```bash
python3 -m nebula_hil plan --profile profiles/local-robinw.yaml
```

Planning never opens ROS, sensor control, or UDP connections. Missing hooks and
permissions are shown as blocked, not omitted. Use repeated `--select` globs to
select cases; a selection matching no cases is an error.

After sourcing your ROS installation, `python3 -m nebula_hil doctor --profile
profiles/local-robinw.yaml` checks the real CLI's `--help`, imports the installed
bindings, loads the configured calibration, and constructs/resets a node-free
decoder. It does not contact hardware; failures here should be fixed before arming
a physical run.

## Passive Acceptance

```bash
python3 -m nebula_hil run --profile profiles/local-robinw.yaml --execute \
  --select cli.readback --select ros.passive --select ros.launch \
  --select python.offline --select ros.replay --select 'ros.clock.*' --select ros.late_subscriber \
  --select cli.download --require-all
```

This issues read-only CLI/control requests, opens/closes passive receivers, and
downloads calibration into the result directory. It never intentionally changes
sensor measurement/network settings. All ROS namespaces are unique. Stop other
drivers first: this project can only lock out other instances of **itself**.

## Configuration and Recovery

CLI mutations stop/restart streaming internally. They require both permissions and
the exact sensor serial; destructive hooks have an additional independent opt-in:

```bash
python3 -m nebula_hil run --profile profiles/local-robinw.yaml --execute \
  --allow-control --allow-disruption --confirm-serial YOUR_ACTUAL_SERIAL \
  --select ros.passive --select 'config.*' --select ros.active --select ros.restart
```

Before each configuration mutation, the runner rechecks serial and snapshots the
affected settings. Missing readback prevents mutation. ROI restores both axes.
Settings are restored/read back and ROS streaming is rechecked even on test failure.
A restore failure stops subsequent admitted tests and flags operator recovery.
The active ROS setup test only permits the **exact existing network settings**;
it never tests changing IP/mask/gateway/destination. Active setup reissues network
commands even when values are identical, so use a bench device, not a production
sensor in service. CLI download success is verified by file contents/consumption,
not only a zero process exit code.

External link/power/PTP/control-plane faults require paired, idempotent `down`/`up`
argv hooks in the profile plus `--allow-external-faults`. No shell interpolation,
root escalation, firewall manipulation, or arbitrary NIC selection is provided.
Use a managed switch/PDU dedicated to the bench. The `up` command is attempted in
the worker and again by the parent; it **must be safe to repeat**. Avoid disrupting
the host management NIC or the workstation's only power/network path.

PTP fault tests require a baseline `time_sync: PTP` and a real, controllable
grandmaster. A diagnostic lock flag is not absolute synchronization accuracy.
Long outages test runtime auto-recovery, not a promise that the driver implements
automatic device reconfiguration after a factory reset.

## Stress

```bash
python3 -m nebula_hil run --profile profiles/local-robinw.yaml --execute \
  --stress --select ros.passive --select ros.soak --max-run-s 7200
```

Adjust `soak_s`, `restart_cycles`, rate/gap/RSS budgets, and command/recovery
deadlines in the lab profile. To add the Cartesian product of the declared settings,
use `--combinations --stress` with control/disruption/serial permissions. Products
larger than 256 cases are refused; split profiles rather than accidentally running
an unbounded campaign. A long configured soak still respects `--max-run-s`.

## Evidence and Exit Status

Each run writes a unique directory under `artifacts/` containing:

- `report.json` and `junit.xml`, case admission reasons, measurements and exceptions.
- The resolved profile, source revision, device serial/firmware/config/status.
- Per-case worker/driver/CLI/hook logs and pre-mutation restoration settings.
- Bounded raw `NebulaPackets` CDR capture for offline/replay comparison.

Capture size is capped; reaching the cap preserves a contiguous prefix and is
reported. Driver logs are capped at 10 MiB per session while excess output is
drained. RSS samples use a bounded ring. The run deadline excludes emergency
restoration time: safety recovery is attempted even after the test budget expires.
Keep artifacts private if serials, addresses, topology, or command arguments are
sensitive. Do not put credentials in hook argv lists.

Exit `0`: no selected tests failed (inspect blocked coverage); `1`: failure or
preflight error; `2`: blocked coverage with `--require-all`. An incomplete selected
campaign is labelled `partial`, never `passed`. Unexpected SIGTERM is handled as
interruption with cleanup. SIGKILL, power loss, and a crashed host cannot run
cleanup; use the recorded restore settings and your lab's independent recovery path.

## Test This Framework Without Hardware

```bash
python3 -m pytest
```

In a virtualenv whose Python differs from ROS's ABI, use
`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest` to prevent unrelated ROS pytest
plugins from being auto-imported. The local pre-commit hooks do this automatically;
with the development environment activated, run `pre-commit run --all-files`.

For explicit synthetic checks against built ROS/Python interfaces:

```bash
ROS_DOMAIN_ID=74 python3 tests/ros_smoke.py \
  --fixtures-dir /home/drwnz/nebula_dev/PR_summaries/validation-20261212/build-seyond/nebula_py
```

That command only sends synthetic UDP to loopback, runs topic replay for all four
models, and exercises the shipped ROS launch route. It is not a physical-device
acceptance result. No hardware tests are collected by ordinary pytest.

See [local validation results](docs/validation.md) for measured coverage, synthetic
ROS/Python results, and the physical acceptance checks that remain outstanding.
