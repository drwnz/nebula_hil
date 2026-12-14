# Nebula Hardware Acceptance Tests

Local, opt-in hardware testing for the **Seyond stack**: FalconK, RobinW,
RobinE1X, and HummingbirdD1. This is a separate Git repository; it does not alter
Nebula, its branches, or the prepared PRs.

## Scope

The primary acceptance surface is the actual ROS driver. Tests also invoke the
real configuration CLI and native Python bindings. Reports distinguish failed,
passed, and blocked coverage. Hardware must already be wired, safely powered,
calibrated, and streaming to the test host before the passive baseline can pass.

| Surface | Automated acceptance |
| ------- | -------------------- |
| CLI | Device/firmware/config/status readback; each configured return/reflectance/time/rate/ROI setting; calibration downloads |
| Settings | Every setting is checked twice: the sensor accepted it, and the stream then matches it - return types against the mode, cloud rate against the frame rate, intensity variation, point density against the ROI, sensor stamps against the host clock |
| ROS | Shipped launch file and direct executable; all three cloud topics; layout/finite coordinates/frame/timestamp; packets; diagnostic counters; receive-endpoint reporting; rate/gap/sequence-gap/RSS budgets |
| Point fields | Every point on every topic: intensity width, published return-type enum, per-topic angle contract, distance against the coordinates, channel/ring index, and scan-relative or absolute per-point timestamps against the frame |
| Reception | Unicast baseline plus declared multicast group and sensor UDP source-port filtering; sensor-time stamping against live hardware, not only replay |
| Offline Python | Real recorded packets; objects and CDR; partition invariance; reset; unsupported input rejection; native output contracts |
| ROS/Python parity | Identical captured stream into topic-replay ROS and Python; ordered metadata/field-data hashes, excluding padding only |
| Recovery | Repeated driver restarts, late cloud subscription, control-plane stream stop/start, sensor reboot, link interruption, power cycle, passive operation without the control plane |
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
and Python adapters, then source the built installation and ROS distro. Profiles
take the Nebula checkout from `NEBULA_SOURCE`; adjust the placeholder paths:

```bash
source /opt/ros/humble/setup.bash
source /path/to/nebula/install/setup.bash
export NEBULA_SOURCE=/path/to/nebula
cd /path/to/nebula_hil
export PYTHONPATH="$PWD/src:${PYTHONPATH:-}"
```

Profile paths expand `~` and `$VARS` when loaded; a relative `calibration_file` is
resolved from the profile's own folder.

The runner needs Python 3.10+ and PyYAML. For an installed command, use a virtual
environment and `pip install -e '.[test,dev]'`. The profile's `python` **must** be the
interpreter compatible with the sourced ROS/binding ABI (on Humble, normally
`/usr/bin/python3`), not an unrelated virtualenv Python version. The worker receives
the framework source path automatically. The installed Nebula CLI also needs its
own dependencies (including Rich); a successful import of this framework is not
proof of a complete ROS installation.

Set `enable_agnocast` to match the build you sourced. The zero-copy and standard
builds are separate runtime contracts; one run accepts one of them, and `report.json`
records which. Accept both by running the campaign twice against both installations.

Copy the matching `profiles/<Model>.example.yaml` to `profiles/local-<device>.yaml`.
Set the physical addresses, UDP ports, exact serial, calibration file, dedicated
ROS domain, and acceptance budgets. Templates intentionally use non-routable
documentation addresses.

Each template's matrix is pre-approved against that model's **published** Seyond
documentation, not against your unit: Falcon Kinetic, Hummingbird D1 and Robin E1X
Plus are documented at 10 FPS, Robin-W at 10-20 FPS, only Falcon Kinetic lists NTP,
and Hummingbird D1 reports a single echo only. A profile that sweeps a value its
model does not publish is refused when it loads, rather than failing part-way
through a run. Review **every matrix value** against your firmware and confirm it
by readback.
Any supported value you leave out is reported as a blocked case, never omitted, so
narrowing coverage stays visible in the report instead of disappearing from it.

### Proving a Setting, Not Only Its Readback

A readback says the sensor agreed to a request; it does not say the sensor obeyed.
Every live case therefore also measures the published cloud and compares it with
the settings in force. The return types are checked against what the decoder can
emit in the accepted mode, the cloud rate against the requested frame rate, the
intensity variation on a declared contrast target, the point density against the ROI,
and - with `use_sensor_time` - the cloud stamps against this host's clock. A
sensor that accepts `Single` and streams second returns fails; so does one that
accepts 20 FPS and sends 10.

Some of those comparisons need a scene that can show the difference. Declare what
your bench can demonstrate under `bench:`:

| Flag | Enables |
| ---- | ------- |
| `multi_return` | `Dual` and `StrongestFurthest` must produce their own return type, not just first returns; only then does an all-strongest `Single` stream count as proof |
| `varied_reflectance` | A constant intensity under `Intensity` or `Reflectivity` becomes a failure |
| `roi_steering` | The point-density centre must track the configured ROI |
| `host_traceable_clock` | Sensor-stamped clouds must stay within `max_clock_skew_s` of this host |

Every flag defaults to false, which records the measurement as **unproven** with
the reason, rather than asserting it. `report.json` carries a `functional_coverage`
rollup of what the run proved and what it only saw accepted, so a green report
never implies a scene demonstrated something it could not. Intensity variation
does not distinguish `Intensity` from `Reflectivity`: both can produce the same
cloud. The report proves only `intensity_variation`, leaves `reflectance_mode`
unproven, and requires calibrated target comparisons for mode acceptance. `None`
has no documented observable signature; its measured range is never asserted.

`time_sync` cases run with `use_sensor_time` switched on, because host-stamped
clouds would make every sync mode look identical. `PTP` additionally requires an
observed `ptp_locked` diagnostic that holds for the whole observation window.

### Per-Point Field Ranges

Every point of every cloud on all three topics is bounds-checked, not merely the
cloud layout. These follow from the driver's own contract and always run:

- `intensity` within the reflectance width 0-255, and integral where the `aw`
  layouts widen the wire uint8 into a float.
- `return_type` within the published `ReturnType` enum.
- `azimuth` within one full turn in the units that topic publishes - radians on
  `seyond_points`, centidegrees on `aw_points_ex` - and never negative, because
  the driver normalises before publishing. `elevation` within a vertical half turn.
- `distance` equal to the magnitude of the published coordinates, since the driver
  derives one from the other. A field read at the wrong offset or scale fails here.
- Per-point timestamps: on `seyond_points` the scan-relative `uint32` must not sit
  on its saturation ceiling, which would mean the scan start was lost rather than
  that the sensor fired 4.29 s into the frame; on `aw_points_ex` the absolute
  double must not precede the cloud's own stamp.

Three further bounds need the device envelope, declared per model under `ranges:`
and approved against that model's published documentation:

| Bound | Checks |
| ----- | ------ |
| `max_distance_m` | No point beyond the model's published maximum detection range |
| `channels` | `channel` and `ring` inside the model's channel count |
| `max_point_time_s` | Per-point timestamps inside one frame |

An omitted bound is reported as unchecked in `functional_coverage`; it is never
assumed satisfied. The HummingbirdD1 template deliberately leaves `channels`
undeclared, because the published channel depends on the compact item size your
unit sends - measure it, then declare it.

Declare alternative receive paths under `receive:` only when the sensor is already
configured to use them. Multicast requires the LiDAR's own `PCS_ENV` `UDP_IP` to
point at the group, which this framework deliberately cannot change; an undeclared
path is reported as blocked.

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
  --select ros.multicast --select ros.udp_source_port --select cli.download --require-all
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
  --select ros.passive --select 'config.*' --select ros.active --select ros.restart \
  --select 'recovery.*'
```

`recovery.stream_restart` and `recovery.reboot` drive the sensor's own control plane
with the real CLI, so they need no managed switch, PDU or grandmaster: an ordinary
bench still gets fault coverage. Both snapshot the measurement configuration first
and fail if a reboot or a stop/start silently loses it. CLI failures exit nonzero,
but success also requires observed silence followed by observed recovery within
`reboot_s`, not just the CLI's exit status. A sensor that
does not resume streaming by itself after a reboot is a reported failure, not a
framework error.

`recovery.driver` calls the live node's `~/recover` service, checks that the same
ROS process survives, and requires resumed clouds on all three topics. This case
uses passive reception and makes no sensor control requests; it still requires
`--allow-disruption` because the receive socket/decoder are replaced.

Before each configuration mutation, the runner rechecks serial and snapshots the
affected settings. Missing readback prevents mutation. ROI restores both axes.
Settings are restored/read back and ROS streaming is rechecked even on test failure.
Baseline parameters and restorable readback values must satisfy the model's
published limits. A setting that the CLI could not restore blocks the mutation
before it starts, even when that value would be accepted on a different model.
A restore failure stops subsequent admitted tests and flags operator recovery.
If an internal stream-stop/reboot worker is killed or fails, the parent rechecks
sensor identity, attempts streaming restart, and verifies recovery independently
of settings restoration. Failed emergency recovery blocks subsequent mutations.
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

Adjust `soak_s`, `restart_cycles`, rate/gap/sequence-gap/RSS budgets, and
command/recovery deadlines in the lab profile. `max_sequence_gaps` defaults to zero:
raise it only with a measured network justification recorded in profile notes. To add the Cartesian product of the declared settings,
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
harness error (`harness.preflight` or `harness.run` in the report); `2`: blocked
coverage with `--require-all`. An incomplete selected campaign is labelled
`partial`, never `passed`, and a case that never returned is `failed`. Unexpected
SIGTERM is handled as interruption with cleanup. SIGKILL, power loss, and a crashed host cannot run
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
ROS_DOMAIN_ID=74 python3 tests/ros_smoke.py --fixtures-dir /path/to/nebula/build/nebula_py
```

That command only sends synthetic UDP to loopback, runs topic replay for all four
models, exercises the shipped ROS launch route and production worker observer,
checks same-process ROS recovery, and decodes all simulator layouts/return modes
with the real C++ Python binding. It is not a physical-device
acceptance result. No hardware tests are collected by ordinary pytest.

`.github/workflows/tests.yml` runs unit/simulator contracts on Python 3.10 and 3.12
and builds Nebula Humble for the loopback ROS smoke on every pull request. Set the
repository variables `NEBULA_TEST_REPOSITORY` and `NEBULA_TEST_REF` to the Nebula
fork and commit or branch containing the Seyond stack; they default to
`drwnz/nebula` and `feat/seyond-python`. Point them at `tier4/nebula` once the
stack is merged there. Pin an accepted commit for reproducibility and update the
variable when the driver API changes. No job arms
physical hardware or invokes lab fault hooks.

See [local validation results](docs/validation.md) for measured coverage, synthetic
ROS/Python results, and the physical acceptance checks that remain outstanding.
