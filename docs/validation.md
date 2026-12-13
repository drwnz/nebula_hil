# Local Framework Validation

Validated on the local ROS Humble installation against the built Seyond stack.
These are framework and synthetic-interface results, not physical sensor results.

## Results

- 337 hardware-free unit tests pass on Python 3.10 and 3.12. The same 337 tests
  also pass when invoked from `/tmp`; profile discovery is anchored to test files
  and all four lab templates and all four simulator profiles are validated.
- Ruff lint/format, local pre-commit hooks, and staged whitespace checks pass.
- `doctor` passes using `/usr/bin/python3`, the real Seyond configuration CLI's
  help/import path, and installed `nebula_py` bindings, without contacting hardware
  or creating a ROS context.
- Synthetic recorded packet streams for FalconK, RobinW, RobinE1X, and HummingbirdD1
  produce three matching Python/ROS replay clouds each, for both recorded-receive
  and sensor timestamps. The fixture timestamps deliberately distinguish the two
  clock selections, preventing vacuous clock-parity assertions.
- The shipped XML launch route receives loopback UDP, publishes 15 clouds on each
  of `seyond_points`, `aw_points`, and `aw_points_ex`, records 15 packet batches,
  and reports healthy packet diagnostics with zero invalid/unsupported/missing-
  calibration/discard counters in the measured smoke run.
- The shipped launch route's reported receive diagnostics match the configuration
  under test: `passive_udp` True against `setup_sensor: false`,
  `receive_destination_ip` equal to the configured host, `destination_from_sensor`
  False with the documented passive control-plane message, and a zero
  `sequence_gap_estimate`. These are the values the new receive-path and sequence-gap
  oracles assert, confirmed against the real driver rather than a mock.
- The functional oracles were exercised against the real driver, not only mocks.
  In the measured smoke run `assert_effects` proved `return_mode` from the
  published cloud ("Every point is a single strongest return", read from the
  `return_type` field of the driver's own output) and correctly recorded
  `reflectance_mode`, `frame_rate`, both ROI axes and `time_sync` as unproven,
  each with the reason and the measured value. The synthetic fixture carries a
  constant zero intensity, and the default `bench:` block records that rather than
  failing it, which is the gating behaviour working as designed.
- The per-point range checks ran on every cloud of all three topics in the smoke
  run and passed against the real driver: the native radian azimuth contract, the
  extended topic's centidegree azimuth, `distance` agreeing with the published
  coordinates, channel indices inside the FalconK bound, published return types,
  and both per-point timestamp forms - the scan-relative `uint32` on
  `seyond_points` and the absolute double on `aw_points_ex`. This also confirms
  the agreement invariants were read correctly from the decoder rather than
  assumed. Each topic is now validated under its own contract; the previous code
  stripped `azimuth` and `elevation` from the `aw` topics before validating, which
  silently skipped every angle check on them.
- Independent record-size, production group-shutdown, simulator CRC/bit-packing,
  persistent HTTP control, calibration-envelope and temporary-stall checks now run
  in the unit suite. The wire builder has 100% statement coverage; the simulator
  server/emitter module has 69%, including all six layouts and three return modes.
- The smoke additionally runs the production worker observer with live loopback
  UDP and packet recording, and calls same-process receiver recovery, requiring
  the original process and resumed clouds on all three topics.
- The combined executed-line union of units and ROS smoke covers 1659/1919
  statements (86%) **including the simulator**. `ros_probe.py` is 92% and
  `worker.py` 72%. The hardware-free suite alone leaves the real ROS paths outside
  its scope; they run in the unattended smoke job.
  These are Python line measurements, not native C++ or physical-feature coverage.

The model-specific baseline and restoration guards reject settings the selected
model cannot accept, before sensor mutation. Regression tests cover unsupported
original rates/time sources/ROI axes, invalid baseline modes and boolean numeric
values; accepted unchanged-rate/ROI sentinels remain valid for the baseline.

The ROS environment emitted rcutils error-state/type-support/parser warnings during
the synthetic run despite all assertions passing. They were not suppressed. Retain
and review these messages on the target ROS installation rather than treating this
smoke run as a clean bill of health for the entire ROS environment.

## Reproduce

With the development environment installed:

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -p pytest_cov \
  --cov=nebula_hil --cov-report=term-missing
pre-commit run --all-files
```

The PR-triggered workflow runs both the units and this smoke unattended; its
`NEBULA_TEST_REF` must resolve to the published compatible driver stack. The union
figure combines both runs under one interpreter, because the smoke test
must use the ROS-compatible Python:

```bash
export COVERAGE_FILE=/tmp/nebula-hil-union PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
/usr/bin/python3 -m coverage run -p --source=nebula_hil,simulator -m pytest -q
/usr/bin/python3 -m coverage run -p --source=nebula_hil,simulator tests/ros_smoke.py \
  --fixtures-dir <nebula_py build directory>
/usr/bin/python3 -m coverage combine && /usr/bin/python3 -m coverage report
```

After sourcing ROS and the built stack, run the `doctor` and explicit
`tests/ros_smoke.py` commands from the main README. Ordinary pytest never arms a
device. Synthetic smoke only uses loopback; it does not invoke fault hooks.

## Remaining Hardware Validation

No physical sensor readback, settings mutation, actual calibration download,
stream stop/start, sensor reboot, grandmaster interruption, switch/PDU action,
live reconnect campaign, or long hardware soak was run. Multicast and UDP
source-port reception are unexercised here because loopback smoke cannot make a
sensor stream to a group; both are reported as blocked until a bench declares them.
No `bench:` capability was declared for this run, so no functional check ran in its
asserting form: multi-return labelling, intensity variation, ROI steering and
sensor-clock skew were recorded as unproven rather than demonstrated. A physical
bench that declares them is what turns those recordings into acceptance.
Supply an operator-reviewed local device profile and paired
lab recovery hooks before arming these tests. Mocked failure-path tests demonstrate
framework control flow, not that a real device will recover from a given fault.

Before publishing this as a general-purpose test project, validate the armed
campaign on at least one isolated physical device, then each additional model and
firmware combination, including the independent acceptance oracles in the bench
checklist. The driver recovery service and its regression tests are committed in
the companion Seyond stack; these results do not establish hosted CI
or physical-device acceptance.
