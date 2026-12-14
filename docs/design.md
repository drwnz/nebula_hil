# Design and Acceptance Boundaries

## Ownership

The parent runner owns admission, the sensor lock, test ordering, wall-clock budgets,
artifacts, and emergency recovery. Short-lived workers isolate ROS contexts, native
state, and subprocess failures. CLI requests use the real `seyond_config.py` through
the configured ROS-compatible interpreter. Structured snapshots import its public
readback functions instead of scraping Rich tables. Its exit status is not sufficient
evidence of successful configuration: independent readback and ROS traffic are required.

ROS probes start the actual installed standalone executable or shipped vendor launch
file, use SensorDataQoS, and poll with deadlines for discovery. No fixed sleep is
used as proof of discovery. A brief post-discovery drain permits DDS handshakes;
acceptance still requires actual message counts. Test namespaces are unique and the
domain is explicitly declared. There is no dependence on another node's diagnostics.

Processes have finite deadlines, and each driver runs in its own session so a launch
parent that ignores SIGINT cannot leave the node orphaned on the sensor's UDP port.
Driver stdout is continuously drained and bounded.
Timed-out worker groups are interrupted and given longer than the worker's own
worst-case cleanup (stopping its command, restoring a fault hook, stopping the
driver) before being terminated/killed. Workers treat SIGTERM like SIGINT, so even
termination unwinds their cleanup and stops the driver's separate session. The parent
attempts fault recovery and settings restoration separately, so one failed worker
does not silently leave the next test running against altered conditions. Paired
hooks must be idempotent. OS-level exclusive locks coordinate local harnesses;
they cannot exclude arbitrary ROS drivers, other hosts, or user processes.

## Oracles

Live clouds must be nonempty, structurally valid, finite, correctly framed, and
timestamp-ordered, and meet declared rate/gap/memory ceilings. Native angular fields
use radians; the extended Autoware output's degree-valued field is not checked as
radians. Packet/calibration/unsupported/discard counters must remain clean during
normal operation, and the estimated sequence gap must stay inside a declared budget
rather than an assumed one, so packet loss cannot pass unnoticed.

The driver reports the endpoint it is actually receiving on, so acceptance checks it
instead of trusting the configuration: `passive_udp` must agree with `setup_sensor`,
a declared multicast run must be received on the group, a passive run on the
configured host address, and an active setup must have had its destination confirmed
by the sensor rather than falling back to the configured endpoint. A fallback is a
reported failure, because an active setup that cannot confirm its destination is not
an accepted setup. Late-subscription checks establish resumed publication, not an
independent proof of complete physical frame geometry.

Offline parity uses **the same captured payloads and recorded receive timestamps**
for ROS replay and Python. It does not compare a live scene to a later capture.
Canonical hashes include headers, field definitions, dimensions and every declared
point field; only padding is omitted. Batching/CDR/reset test the adapter contracts,
not sensor calibration accuracy. Capture failures block dependent acceptance.

Configuration coverage has two levels: one factor at a time and an explicit optional
Cartesian matrix. A profile describes tested firmware capability, not the driver's
entire enum. Removing a value narrows coverage and must be justified in profile notes;
every enumerated value the driver accepts but the profile omits is still planned, as
a blocked case, so narrowing is visible in the report rather than invisible. Templates
are approved per model against published documentation, which differs between models:
treating one model's limits as another's is the error this guards against.
Do not label a campaign exhaustive without reviewing those choices and blocked cases.

Cloud acceptance works at two depths. The layout checks ask whether the message
is well formed; the per-point checks ask whether each point is a point the driver
could legitimately have produced. The second catches what the first cannot: a
field read at the wrong offset, a scale applied twice, a clamp that fired. The
strongest of these is free of any device envelope, because `add_point()` derives
`distance` from the coordinates and normalises `azimuth` before publishing, so
the published fields must agree with each other whatever the sensor was doing.
The per-point timestamp is checked against its saturation ceiling for the same
reason: `to_scan_relative_timestamp_ns()` clamps rather than wrapping, so a point
sitting on `UINT32_MAX` reports a lost scan start, not a late firing.

Each topic publishes its own contract and is checked under it, rather than having
the inconvenient fields stripped before validation. `seyond_points` carries native
radians and a scan-relative `uint32`; `aw_points_ex` carries centidegrees and an
absolute double offset from the cloud stamp. Checking the extended topic as if it
were native would have forced the angle checks off entirely, which is what the
earlier field-stripping did.

Bounds that need to know the device - maximum range, channel count, frame span -
are declared per model under `ranges:`, approved against published documentation
the same way the setting matrix is. An omitted bound is reported as unchecked in
`functional_coverage` rather than defaulted to something permissive, because a
default wide enough to be safe for every model would catch nothing on any of them.

A setting is accepted and applied, and those are separate claims. The readback
after a change only shows the sensor agreed; the stream shows whether it obeyed.
Each live case therefore measures the published cloud alongside the readback.
`return_type` is compared against the set `classify_return()` can emit in the
accepted wire mode, so a mode the sensor silently ignored shows up as a return
type no other mode produces. The cloud rate is compared against the requested
frame rate within a declared fraction. Intensity variation is checked on a declared
contrast target, but never treated as proof of which reflectance mode was applied.
The point-density centre is compared against the ROI. With
`use_sensor_time`, cloud stamps are compared against this host's clock, which is
why `config.time_sync.*` cases turn sensor stamping on: host-stamped clouds carry
no evidence of the sync mode at all.

Several of those comparisons depend on the physical scene, not the driver. A
featureless wall produces no second returns and no intensity contrast, so a strict
assertion there would fail honest benches and a silent pass would overstate what
was seen. The profile's `bench:` block resolves this explicitly: each flag the
operator sets turns the matching comparison into an assertion, and each flag left
false records the measurement as unproven, with the reason and the measured value,
in the report's `functional_coverage` rollup. The default proves nothing it cannot
see. Neither intensity variation nor a readback distinguishes `Intensity` from
`Reflectivity` without a calibrated physical target oracle; `reflectance_mode`
remains unproven. `None` has no documented observable signature either.

Recovery includes same-process ROS receiver/decoder restart via `~/recover`, which
must return success and resume all three outputs without replacing the process.
Separately, the sensor's own control plane can stop, start and reboot the
device, so stream and reboot recovery need no lab infrastructure and both assert that
the measurement configuration survived. External link, power, PTP and control-plane
faults need paired hooks because nothing in the protocol can cause them.
After failed or killed stream/reboot workers the parent verifies identity and
attempts an emergency start independently of measurement-setting restoration.

PTP tests require real lock before injecting grandmaster loss, an observed unlock,
and observed relock afterward. They do not infer nanosecond accuracy from a boolean.
Absolute offset, grandmaster identity/profile, host clock discipline, and calibrated
reference measurements remain lab-specific acceptance requirements.

## Extension Points

Add a named case and worker operation for a newly exposed feature, add permission
requirements to the catalog, and test both the operation and failure/cleanup paths.
Do not add arbitrary setup shell strings or silently infer capabilities by trying
destructive commands. Additional vendors should have their own profile validator,
control adapter, schema expectations, and capability catalog; share only process,
capture, reporting, and scheduling infrastructure with proven identical contracts.

Future bench-specific adapters can add physical target geometry, precise PTP offset,
managed network counters/drop injection, thermal/load instruments, and redundant
management paths for safe network readdressing. Report these as unautomated until
an actual measured oracle exists. Hardware tests complement rather than replace
Nebula's unit tests, sanitizers, protocol fuzzing, and multi-distro CI.
