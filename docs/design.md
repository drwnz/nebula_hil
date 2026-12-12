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

Processes have finite deadlines. Driver stdout is continuously drained and bounded.
Timed-out worker groups are interrupted, then terminated/killed if needed. The parent
attempts fault recovery and settings restoration separately, so one failed worker
does not silently leave the next test running against altered conditions. Paired
hooks must be idempotent. OS-level exclusive locks coordinate local harnesses;
they cannot exclude arbitrary ROS drivers, other hosts, or user processes.

## Oracles

Live clouds must be nonempty, structurally valid, finite, correctly framed, and
timestamp-ordered, and meet declared rate/gap/memory ceilings. Native angular fields
use radians; the extended Autoware output's degree-valued field is not checked as
radians. Packet/calibration/unsupported/discard counters must remain clean during
normal operation. Late-subscription checks establish resumed publication, not an
independent proof of complete physical frame geometry.

Offline parity uses **the same captured payloads and recorded receive timestamps**
for ROS replay and Python. It does not compare a live scene to a later capture.
Canonical hashes include headers, field definitions, dimensions and every declared
point field; only padding is omitted. Batching/CDR/reset test the adapter contracts,
not sensor calibration accuracy. Capture failures block dependent acceptance.

Configuration coverage has two levels: one factor at a time and an explicit optional
Cartesian matrix. A profile describes tested firmware capability, not the driver's
entire enum. Removing a value narrows coverage and must be justified in profile notes.
Do not label a campaign exhaustive without reviewing those choices and blocked cases.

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
