# Bench Acceptance Checklist

## Before Arming

- Record exact sensor serial, model, firmware, mounting and native packet format.
- Use a dedicated bench; disconnect vehicle/autonomy consumers. Verify optical and
  electrical safety and avoid aiming into people or reflective hazards.
- Retain an independent management path and original configuration outside this host.
- Approve each parameter-matrix value using the device's actual documentation and
  readback. Include all supported return/time/reflectance modes, ROI bounds and frame
  rates; explain unsupported values in profile notes. Template matrices follow each
  model's published datasheet and are not proof of your unit's firmware support.
  Read the blocked cases in `plan`: every supported value you did not select appears
  there, and a narrowed matrix must be a decision, not an oversight.
- Answer the `bench:` questions honestly. Each flag says the scene can show a
  setting's effect, and turns that measurement from recorded evidence into an
  assertion: `multi_return` for a target that returns a second echo,
  `varied_reflectance` for surfaces of differing reflectivity, `roi_steering` for a
  scene uniform enough that moving the ROI moves the point density, and
  `host_traceable_clock` for a sensor time source this host shares. Leaving one
  false is not a failure; claiming one the bench does not have is.
- Review `frame_rate_tolerance`, `roi_tolerance_deg` and `max_clock_skew_s` against
  the bench. They decide when an accepted setting counts as actually applied.
- Approve the `ranges:` envelope against the device's published documentation:
  `max_distance_m`, `channels` and `max_point_time_s` bound every published point.
  Confirm `max_point_time_s` covers the slowest frame rate in your matrix. An
  omitted bound is reported as unchecked, so leaving one out is a decision to
  record, not a default to inherit.
- Decide whether the zero-copy build is in scope. `enable_agnocast` accepts one build
  per run; accepting both means running the campaign against both installations.
- Declare `receive.multicast_ip` or `receive.udp_source_port` only after configuring
  the sensor to stream that way. Multicast needs the LiDAR's `PCS_ENV` `UDP_IP`
  changed, which this framework will not do for you.
- Supply genuine model/device calibration, including the matching compact angle
  table. Check that passive UDP already works before enabling any mutation test.
- Confirm host address, ports, namespace/domain, multicast topology if used, target
  destination, and absence of competing drivers.
- Review paired external fault hooks. They must be bounded, idempotent, and unable
  to cut the host's only management network/power path.
- Review rate, gap, memory and convergence budgets against the actual selected frame
  rate, host resources, and DDS settings. Do not increase thresholds merely to hide
  unexplained failures.

## Run Order

1. `plan`: review admitted/blocked coverage without device access.
2. `doctor`: verify CLI, compiled bindings, calibration and ROS installation.
3. Passive baseline, shipped launch, Python batching/CDR/reset, both timestamp
   selections, ROS replay, and calibration download checks.
4. One-factor configuration tests, exact-network active ROS setup, and restart cycles.
5. Control-plane recovery: stream stop/start and reboot, confirming the measurement
   configuration survived each. These need no switch, PDU or grandmaster.
6. Approved link/control-plane/PTP/power faults with independent recovery available.
7. Long soak and, where justified, the declared Cartesian configuration matrix.
8. Read `functional_coverage` in `report.json`: every setting listed under
   `unproven` was accepted by the sensor but not demonstrated by this bench.
   Decide for each whether the scene should be improved or the gap accepted.
9. Review all JSON/JUnit/logs, blocked coverage, and restoration evidence, then
   independently verify the device's final configuration and streaming state.

## Additional Physical Oracles

These checks are not automatically certified by the generic runner:

- Surveyed targets for absolute range, axis orientation, vertical envelope, ring
  mapping, calibration accuracy and FoV/ROI boundaries.
- A controlled multi-target/partially transmissive scene for strongest/furthest
  echo selection. With `bench.multi_return` declared, the runner asserts that each
  multi-return mode produces its own return label, which is an interface oracle on
  the decoder's classification, not a physical measurement of the echoes.
- Known-intensity/reflectivity targets for reflectance response and saturation.
  `bench.varied_reflectance` only asserts that the intensity field varies; the
  absolute response curve and the difference between `Intensity` and
  `Reflectivity` still need calibrated targets and a side-by-side comparison of
  the per-mode intensity ranges recorded in `functional_coverage`.
- External timing instrumentation for absolute PTP offset, grandmaster/profile
  correctness, leap/clock-step handling and inter-sensor timing.
- A controlled network for MTU effects, packet loss, duplication, reordering,
  congestion, rate limits and externally observed loss counts. The runner checks the
  driver's own sequence-gap estimate and its reported receive endpoint, which is an
  interface oracle, not an independent measurement of what the network delivered.
- A redundant management path for persistent sensor IP/mask/gateway readdressing.
- Thermal/electrical/environmental tests and optical/functional-safety certification.

ROS/Python parity intentionally shares the native decoder, so it is an interface
oracle, not an independent physical/vendor decoding oracle. Nebula's unit tests
against SDK geometry and checksum known answers remain necessary. A report with
all selected automated cases passing does not imply these physical checks passed.
