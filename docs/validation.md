# Local Framework Validation

Validated on the local ROS Humble installation against the built Seyond stack.
These are framework and synthetic-interface results, not physical sensor results.

## Results

- 104 hardware-free unit tests pass.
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
- The combined executed-line union of unit tests and explicit ROS smoke covers
  786/968 framework statements (81.2%) at this snapshot. This is Python framework
  line coverage, not native C++ coverage or exhaustive physical-feature coverage.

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

After sourcing ROS and the built stack, run the `doctor` and explicit
`tests/ros_smoke.py` commands from the main README. Ordinary pytest never arms a
device. Synthetic smoke only uses loopback; it does not invoke fault hooks.

## Remaining Hardware Validation

No physical sensor readback, settings mutation, actual calibration download,
grandmaster interruption, switch/PDU action, live reconnect campaign, or long
hardware soak was run. Supply an operator-reviewed local device profile and paired
lab recovery hooks before arming these tests. Mocked failure-path tests demonstrate
framework control flow, not that a real device will recover from a given fault.

Before publishing this as a general-purpose test project, validate the armed
campaign on at least one isolated physical device, then each additional model and
firmware combination, including the independent acceptance oracles in the bench
checklist. The Nebula feature/PR branches remain untouched.
