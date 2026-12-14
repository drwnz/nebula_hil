# Seyond sensor simulator

A loopback stand-in for a Seyond LiDAR: it speaks the HTTP and TCP control
protocol the driver actually uses, and emits real wire-format UDP point packets.
It exists so the driver and this framework can be exercised — including every
malformed-input path — without a device on the bench.

It is a test fixture, not a model of a sensor's optics. Geometry is synthetic:
angles sweep so successive frames differ, and radii and reflectances vary so a
constant field is visible as a fault. Nothing here should be read as a
specification of how a real unit behaves.

## Why it can be trusted

`seyond_packets.py` builds packets field by field from the same layout as
`nebula_seyond_decoders/include/nebula_seyond_decoders/seyond_packet.hpp`, and
asserts every struct size against that header's `static_assert` values, so a
layout drift on either side fails loudly instead of producing packets the
decoder quietly drops.

`tests/test_simulator.py` pins CRC-32C against independent standard and captured
known answers, bit packing against native wire goldens, and all six layouts across
three return modes. The PR-triggered ROS smoke also decodes those 18 combinations
through the real native Python binding, checking point counts and finite geometry.
These checks validate synthetic protocol compatibility, not physical sensor
calibration or firmware behavior.

## Coverage

All four models the driver supports, with the packet layouts the vendor SDK
converts for each:

| Model | Layout | Item type | Decoder path | Calibration |
| ----- | ------ | --------- | ------------ | ----------- |
| FalconK | sphere | 1 | `parse_falcon_k` | compiled-in tables |
| RobinW | sphere | 7 | `parse_robin_w_sphere` | none required |
| RobinW | compact | 13 | `parse_robin_compact` | 6-set anglehv table required |
| RobinE1X | compact | 16 | `parse_robin_compact` | 12-set anglehv table required |
| HummingbirdD1 | compact | 22 | `parse_hummingbird_d1` | 192 x 256 anglehv table required |

FalconK packets use the protocol 1 short header; the others use the full header.
The Robin E1X is the vendor's Robin Elite: its scan ids 12-23 are inset lines,
published as lines 96-191.

FalconK has no compact layout and RobinE1X and HummingbirdD1 have no enhanced one, so
`--layout` is clamped to whichever the model actually supports rather than
emitting packets the decoder is right to reject.

Compact layouts are rejected outright unless an anglehv calibration table is
present and large enough, so the simulator serves a generated table sized exactly
to each model's gate (`has_compact_calibration`), wrapped in the data-packet
header the sensor puts on it and the driver strips. Table angles are laid out to
fall inside the compact field-of-view gate, which silently drops beams outside it.

Several sensor behaviours are mirrored deliberately, because without them the
driver looks broken when it is not, or is wrong without anything noticing:

- The driver writes three fields to `udp_ports_ip` but reads a fourth back for
  the destination IP, so the simulator appends it on read, as a real unit does.
- Calibration files are served over the TCP binary protocol the CLI expects — a
  4-byte big-endian length, the body, then an optional 32-digit MD5 trailer — not
  as a text reply, and `get_status`/`get_mode_status` answer in the key=value and
  `mode,premode,status,ms` forms the CLI parses.
- `SeyondHwInterface::requires_direct_start_command()` excludes HummingbirdD1, so
  a D1 is never sent `start` and must stream on its own. `--require-start`
  therefore does not apply to that model.
- `start` and `stop` are accepted on both control transports, but only HTTP
  answers them. The driver sends them over TCP without awaiting a reply, while
  `raw_command()` in the CLI tries HTTP on 8010 first and treats an empty body as
  a failure, so a silent HTTP reply would send it back to a silent TCP port.
- `get_model` answers with one letter, prefixed, as `lidar_communication.cpp`
  parses it (`"model: %c"`): `k` for FalconK and `w` for RobinW. Those are the
  only letters the vendor SDK names; it gives none for Robin E1X Plus or
  Hummingbird D1, so both answer `?` here. Tooling meets an unrecognised letter
  exactly as it would on the real part, instead of one this simulator made up
  and then rewarded. Name those two with the CLI's `--sensor-model`.
- Every model keeps its frame rate in `motor galvo_framerate`, the one key the
  SDK uses: `lidar_util` writes it whatever is on the other end, and
  `get_frame_rate` reads `galvo_framerate` out of the running mode's section.
  A write to any other section is accepted and then has no effect, so a driver
  that writes the wrong key is caught here instead of on hardware. The TCP
  `get_frame_rate` command answers for every model; the SDK itself only asks
  the Robins that way.
- `save_config` and `save_network` are rejected. Neither appears in any SDK
  source or any manual, so a driver that sends one meets the error it would
  meet on the device rather than a simulator agreeing that it worked.

## Running it

Start the simulator, then point the driver or the framework at loopback:

```bash
python3 simulator/seyond_sim.py --model RobinW --layout compact
python3 -m nebula_hil run --profile profiles/Simulator.RobinW.yaml --execute
```

There is one profile per model — `profiles/Simulator.<Model>.yaml` — each on its
own `ros_domain_id` so runs do not collide. They differ from the lab examples in
four honest ways: loopback addresses and a `SIM…` serial; passive `setup_sensor: false`
for the baseline, with separate explicitly admitted control cases; `channels` set to the bound the
decoder can structurally emit for that model; and `bench` flags that claim only
what the simulator can actually demonstrate. `time_sync` is restricted to `Host`:
PTP needs a grandmaster, so it is reported blocked rather than failed.

Compact models need a calibration table on disk, because the framework's passive
baseline runs with `setup_sensor: false` and the driver therefore never fetches
one. Generate it once per model from the repository root; the profiles already
point at these paths, relative to `profiles/`, and `simulator/generated/` is
git-ignored. Export `NEBULA_SOURCE` as described in the main README first:

```bash
for m in RobinW RobinE1X HummingbirdD1; do
  python3 simulator/seyond_sim.py --model "$m" \
    --dump-anglehv "simulator/generated/$m.anglehv.bin" --dump-only
done
```

Useful flags: `--model`, `--layout`, `--require-start`, `--blocks`, `--packets`,
`--rate`, `--duration`, `--stall-after`/`--stall-s`, `--log-commands`,
`--dump-anglehv`/`--dump-only`, and `--fault` (repeatable).

## Fault modes

Each `--fault` injects a case the driver claims to defend against, so the defence
is tested rather than assumed.

Packet plane: `bad-checksum`, `truncated`, `runt`, `oversize-size-field`,
`undersize-size-field`, `giant-item-number`, `unsupported-type`,
`mismatched-return-mode`, `duplicate-frames`, `reordered-frames`, `frozen-index`,
`no-last-subframe`, `never-first-subframe`, `allow-oversize-datagram`.

Control plane: `http-500`, `http-error-reply`, `http-timeout`, `http-keepalive`,
`huge-http-response`, `tcp-timeout`, `tcp-error-reply`, `reject-set`.

Calibration download: `cal-md5-mismatch` (a corrupt trailer, which the CLI must
refuse rather than write) and `cal-no-trailer` (older firmware that omits the
digest, which the CLI must still accept).

Calibration: `anglehv-garbage` (not a table at all), `anglehv-short` (well formed
but below the model's minimum, which the size gate must reject rather than index
past), and `anglehv-truncated` (declared size larger than the bytes delivered,
which must be discarded outright: a kept wrapper puts every entry one header out
of phase, clears the size gate anyway, and places points at wrong angles with no
warning, the only sign being a point count that quietly falls).

`http-keepalive` is worth singling out. The default reply carries
`Connection: close`, as embedded sensor servers do; this fault restores HTTP/1.1
keep-alive, which is what a proxy or a different firmware would do.
