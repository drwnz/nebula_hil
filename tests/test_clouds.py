import math
import struct
from copy import deepcopy
from types import SimpleNamespace as NS

import pytest

from nebula_hil.clouds import combine, digest, measure, validate
from nebula_hil.ros_probe import RosProbe


def cloud():
    return NS(
        header=NS(frame_id="lidar", stamp=NS(sec=1, nanosec=2)),
        height=1,
        width=2,
        point_step=16,
        row_step=32,
        fields=[
            NS(name=name, offset=i * 4, datatype=7, count=1)
            for i, name in enumerate(("x", "y", "z"))
        ],
        is_bigendian=False,
        is_dense=True,
        data=bytearray(struct.pack("<fff4xfff4x", 1, 2, 3, 4, 5, 6)),
    )


def test_digest_padding_only():
    original = cloud()
    assert validate(original, "lidar") == 1_000_000_002
    padded = deepcopy(original)
    padded.data[12:16] = b"abcd"
    assert digest(original) == digest(padded)
    padded.data[0] ^= 1
    assert digest(original) != digest(padded)
    changed = deepcopy(original)
    changed.header.stamp.sec += 1
    assert digest(original) != digest(changed)


@pytest.mark.parametrize(
    "attribute,value",
    [
        ("row_step", 1),
        ("width", 0),
        ("data", b"short"),
    ],
)
def test_bad_layout(attribute, value):
    message = cloud()
    setattr(message, attribute, value)
    with pytest.raises(AssertionError):
        validate(message, "lidar")


def test_bad_frame_and_nan():
    message = cloud()
    with pytest.raises(AssertionError):
        validate(message, "other")
    message.data[:4] = struct.pack("<f", float("nan"))
    with pytest.raises(AssertionError, match="Nonfinite"):
        validate(message, "lidar")


@pytest.mark.parametrize("datatype,count,offset", [(99, 1, 0), (7, 0, 0), (7, 1, 100), (2, 1, 0)])
def test_invalid_field(datatype, count, offset):
    message = cloud()
    message.fields[0].datatype, message.fields[0].count, message.fields[0].offset = (
        datatype,
        count,
        offset,
    )
    with pytest.raises(AssertionError):
        validate(message, "lidar")


def test_native_azimuth_must_stay_inside_one_turn():
    message = cloud()
    message.fields.append(NS(name="azimuth", offset=12, datatype=7, count=1))
    message.data[12:16] = struct.pack("<f", 90)
    with pytest.raises(AssertionError, match="azimuth outside"):
        validate(message, "lidar")
    # The identical value is ordinary centidegrees on the extended topic.
    validate(message, "lidar", layout="extended")


def test_negative_azimuth_is_a_contract_break_not_a_wrap():
    message = cloud()
    message.fields.append(NS(name="azimuth", offset=12, datatype=7, count=1))
    message.data[12:16] = struct.pack("<f", -0.5)
    for layout in ("native", "extended"):
        with pytest.raises(AssertionError, match="azimuth outside"):
            validate(message, "lidar", layout=layout)


def test_elevation_cannot_leave_the_vertical_half_turn():
    message = cloud()
    message.fields.append(NS(name="elevation", offset=12, datatype=7, count=1))
    message.data[12:16] = struct.pack("<f", 2.0)
    with pytest.raises(AssertionError, match="elevation outside"):
        validate(message, "lidar")


@pytest.mark.parametrize("level", [b"\x00", 0])
def test_diagnostics_uint8_variants(level):
    probe = RosProbe.__new__(RosProbe)
    probe.namespace = "/test"
    probe.diag, probe.diag_seen = {}, set()
    other = NS(name="/other: seyond_packets", level=2, message="wrong", values=[])
    current = NS(
        name="/test/driver: seyond_packets",
        level=level,
        message="ok",
        values=[NS(key="packets", value="42")],
    )
    probe._diagnostics(NS(status=[other, current]))
    assert probe.diag == {"packets": "42", "level": 0, "message": "ok"}
    assert probe.diag_seen == {0}


def test_probe_callback_counts_and_hash_rejection():
    probe = RosProbe.__new__(RosProbe)
    probe.params = {"frame_id": "lidar"}
    probe.counts, probe.first, probe.last, probe.max_gap, probe.last_stamp = {}, {}, {}, {}, {}
    probe.hashes, probe.errors, probe.expected_hashes = [], [], None
    probe.effect, probe.max_skew_s = {}, 0.0
    probe.profile = NS(ranges={})
    probe._cloud("seyond_points", cloud())
    assert probe.errors == []
    assert probe.counts["seyond_points"] == 1 and len(probe.hashes) == 1
    # Each accepted cloud also feeds the functional evidence, not only the hash.
    assert probe.effect["clouds"] == 1 and probe.effect["points"] > 0
    probe.expected_hashes = ["incorrect", "incorrect"]
    probe._cloud("seyond_points", cloud())
    assert "differs" in probe.errors[0]


def streaming_probe(limits=None, params=None, diag=None):
    probe = RosProbe.__new__(RosProbe)
    probe.profile = NS(
        limits={
            "min_clouds": 1,
            "min_rate_hz": 1,
            "max_gap_s": 30,
            "max_sequence_gaps": 0,
            **(limits or {}),
        }
    )
    probe.params = {
        "launch_hw": True,
        "setup_sensor": False,
        "host_ip": "192.0.2.100",
        **(params or {}),
    }
    now = __import__("time").monotonic()
    probe.counts = dict.fromkeys(("seyond_points", "aw_points", "aw_points_ex"), 3)
    probe.first = dict.fromkeys(probe.counts, now - 1)
    probe.last = dict.fromkeys(probe.counts, now)
    probe.max_gap = dict.fromkeys(probe.counts, 0)
    probe.packet_count = 10
    probe.diag = {
        "packets": "10",
        "invalid_packets": "0",
        "unsupported_packets": "0",
        "missing_calibration_packets": "0",
        "discarded_scans": "0",
        "sequence_gap_estimate": "0",
        "level": 0,
        "passive_udp": "True",
        "receive_destination_ip": "192.0.2.100",
        "destination_from_sensor": "False",
        "control_plane": "Passive UDP reception; sensor control disabled",
    }
    probe.diag.update(diag or {})
    return probe


def test_healthy_stream_accepted():
    streaming_probe().assert_stream()


def test_sequence_gaps_respect_the_declared_budget():
    with pytest.raises(AssertionError, match="sequence gaps"):
        streaming_probe(diag={"sequence_gap_estimate": "4"}).assert_stream()
    streaming_probe(
        limits={"max_sequence_gaps": 4}, diag={"sequence_gap_estimate": "4"}
    ).assert_stream()


def test_missing_sequence_gap_diagnostic_fails():
    probe = streaming_probe()
    del probe.diag["sequence_gap_estimate"]
    with pytest.raises(AssertionError, match="sequence_gap_estimate"):
        probe.assert_stream()


@pytest.mark.parametrize("key", ["passive_udp", "receive_destination_ip", "control_plane"])
def test_missing_receive_diagnostic_fails(key):
    probe = streaming_probe()
    del probe.diag[key]
    with pytest.raises(AssertionError, match="Missing receive diagnostic"):
        probe.assert_stream()


def test_passive_flag_must_match_setup_sensor():
    with pytest.raises(AssertionError, match="contradicts setup_sensor"):
        streaming_probe(diag={"passive_udp": "False"}).assert_stream()


def test_unexpected_receive_endpoint_fails():
    with pytest.raises(AssertionError, match="not the host"):
        streaming_probe(diag={"receive_destination_ip": "192.0.2.77"}).assert_stream()


def test_multicast_must_be_received_on_the_group():
    params = {"multicast_ip": "239.192.0.10"}
    with pytest.raises(AssertionError, match="not the group"):
        streaming_probe(params=params).assert_stream()
    streaming_probe(params=params, diag={"receive_destination_ip": "239.192.0.10"}).assert_stream()


def test_active_setup_must_confirm_the_endpoint_with_the_sensor():
    params = {"setup_sensor": True}
    diag = {"passive_udp": "False", "control_plane": "Destination query unavailable"}
    with pytest.raises(AssertionError, match="did not confirm"):
        streaming_probe(params=params, diag=diag).assert_stream()
    streaming_probe(params=params, diag={**diag, "destination_from_sensor": "True"}).assert_stream()


def test_replay_has_no_receive_path_to_check():
    probe = streaming_probe(params={"launch_hw": False})
    for key in (
        "passive_udp",
        "receive_destination_ip",
        "destination_from_sensor",
        "control_plane",
    ):
        del probe.diag[key]
    probe.assert_stream()


def measured_cloud(points):
    """A native-layout cloud carrying the fields the functional oracles read."""
    data = bytearray()
    for intensity, return_type, azimuth, elevation in points:
        data += struct.pack("<fffBB2xff", 1.0, 2.0, 3.0, intensity, return_type, azimuth, elevation)
    names = (("x", 0, 7), ("y", 4, 7), ("z", 8, 7), ("intensity", 12, 2))
    names += (("return_type", 13, 2), ("azimuth", 16, 7), ("elevation", 20, 7))
    return NS(
        header=NS(frame_id="lidar", stamp=NS(sec=1, nanosec=2)),
        height=1,
        width=len(points),
        point_step=24,
        row_step=24 * len(points),
        fields=[
            NS(name=name, offset=offset, datatype=kind, count=1) for name, offset, kind in names
        ],
        is_bigendian=False,
        is_dense=True,
        data=data,
    )


def test_measure_reports_the_fields_the_settings_change():
    stats = measure(measured_cloud([(10, 3, 0.1, 0.0), (200, 8, 0.3, 0.2)]))
    assert stats["points"] == 2
    assert stats["return_types"] == {3, 8}
    assert stats["intensity"] == (10.0, 200.0, 105.0, 2)
    assert stats["azimuth"][0] == pytest.approx(0.1) and stats["azimuth"][1] == pytest.approx(0.3)


def test_measure_tolerates_a_cloud_without_those_fields():
    stats = measure(cloud())
    assert stats == {"points": 2, "return_types": set()}


def test_combine_accumulates_without_keeping_every_cloud():
    effect = {}
    combine(effect, measure(measured_cloud([(10, 3, 0.0, 0.0)])))
    combine(effect, measure(measured_cloud([(200, 1, 1.0, 0.5), (100, 3, 1.0, 0.5)])))
    assert effect["clouds"] == 2 and effect["points"] == 3
    assert effect["return_types"] == {1, 3}
    # Weighted by points, so a large cloud is not outvoted by a small one.
    assert effect["intensity"][:3] == pytest.approx((10.0, 200.0, (10 + 150 * 2) / 3))
    assert effect["azimuth"][2] == pytest.approx(2 / 3)


def test_observed_rate_is_measured_over_the_window():
    probe = streaming_probe()
    # Three clouds one second apart on either side: two intervals, so 2 Hz.
    assert probe.rate("seyond_points") == pytest.approx(2.0)
    assert probe.rate("absent") == 0.0


def test_effects_are_checked_against_the_profile_and_the_measured_stream():
    probe = streaming_probe(
        limits={"frame_rate_tolerance": 0.2, "roi_tolerance_deg": 5.0, "max_clock_skew_s": 1.0},
        params={"return_mode": "Single", "frame_rate": 2.0, "use_sensor_time": False},
    )
    probe.profile.bench = dict.fromkeys(
        ("varied_reflectance", "roi_steering", "host_traceable_clock"), False
    ) | {"multi_return": True}
    probe.profile.ranges = {"max_distance_m": 500.0}
    probe.max_skew_s = 0.0
    probe.effect = {}
    combine(probe.effect, measure(measured_cloud([(10, 3, 0.0, 0.0), (90, 3, 0.1, 0.0)])))
    evidence = probe.assert_effects()
    assert "frame_rate" in evidence["proven"] and "return_mode" in evidence["proven"]
    # The same stream under a mode it contradicts must fail, not merely be noted.
    probe.params["return_mode"] = "Single"
    probe.effect = {}
    combine(probe.effect, measure(measured_cloud([(10, 8, 0.0, 0.0)])))
    with pytest.raises(AssertionError, match="only another return mode"):
        probe.assert_effects()


def test_resetting_measurement_drops_the_previous_window_evidence():
    probe = streaming_probe()
    probe.effect, probe.max_skew_s, probe.last_stamp = {"clouds": 5}, 9.0, {}
    probe.reset_measurement()
    assert probe.effect == {} and probe.max_skew_s == 0.0


def full_cloud(points, stamp=(1, 0), layout="native"):
    """A cloud carrying every field the per-point range checks read."""
    data = bytearray()
    for x, y, z, intensity, return_type, channel, point_time in points:
        distance = math.sqrt(x * x + y * y + z * z)
        azimuth = math.atan2(-y, x) % (2 * math.pi)
        elevation = math.atan2(z, math.hypot(x, y))
        if layout == "extended":
            data += struct.pack(
                "<fffBB2xH2xfffd",
                x,
                y,
                z,
                0,
                return_type,
                channel,
                math.degrees(azimuth) * 100.0,
                elevation,
                distance,
                stamp[0] + stamp[1] / 1e9 + point_time / 1e9,
            )
        else:
            data += struct.pack(
                "<fffBB2xH2xfffI4x",
                x,
                y,
                z,
                intensity,
                return_type,
                channel,
                azimuth,
                elevation,
                distance,
                point_time,
            )
    names = [("x", 0, 7), ("y", 4, 7), ("z", 8, 7), ("intensity", 12, 2)]
    names += [("return_type", 13, 2), ("channel", 16, 4), ("azimuth", 20, 7)]
    names += [("elevation", 24, 7), ("distance", 28, 7)]
    if layout == "extended":
        names[3] = ("intensity", 12, 2)
        names += [("time_stamp", 32, 8)]
        step = 40
    else:
        names += [("time_stamp", 32, 6)]
        step = 40
    return NS(
        header=NS(frame_id="lidar", stamp=NS(sec=stamp[0], nanosec=stamp[1])),
        height=1,
        width=len(points),
        point_step=step,
        row_step=step * len(points),
        fields=[NS(name=n, offset=o, datatype=t, count=1) for n, o, t in names],
        is_bigendian=False,
        is_dense=True,
        data=data,
    )


HEALTHY = [(10.0, 2.0, 1.0, 120, 3, 7, 5_000_000)]
ENVELOPE = {"max_distance_m": 500.0, "channels": 512, "max_point_time_s": 0.2}


def test_a_well_formed_point_passes_every_range_check():
    assert validate(full_cloud(HEALTHY), "lidar", ranges=ENVELOPE) == 1_000_000_000


def test_a_point_beyond_the_published_range_fails():
    far = [(400.0, 300.0, 0.0, 10, 3, 7, 0)]
    validate(full_cloud(far), "lidar", ranges={"max_distance_m": 500.0})
    with pytest.raises(AssertionError, match="distance outside"):
        validate(full_cloud(far), "lidar", ranges={"max_distance_m": 150.0})


def test_an_undeclared_range_bound_accepts_any_distance():
    validate(full_cloud([(400.0, 300.0, 0.0, 10, 3, 7, 0)]), "lidar")


def test_a_channel_outside_the_model_count_fails():
    with pytest.raises(AssertionError, match="channel outside"):
        validate(full_cloud([(1.0, 0.0, 0.0, 10, 3, 600, 0)]), "lidar", ranges=ENVELOPE)


def test_a_return_type_outside_the_published_enum_fails():
    with pytest.raises(AssertionError, match="outside the published enum"):
        validate(full_cloud([(1.0, 0.0, 0.0, 10, 11, 7, 0)]), "lidar", ranges=ENVELOPE)


def test_a_distance_that_contradicts_the_coordinates_fails():
    message = full_cloud(HEALTHY)
    message.data[28:32] = struct.pack("<f", 99.0)
    with pytest.raises(AssertionError, match="distance disagrees"):
        validate(message, "lidar", ranges=ENVELOPE)


def test_a_point_timestamp_past_the_frame_fails():
    late = [(1.0, 0.0, 0.0, 10, 3, 7, 500_000_000)]
    with pytest.raises(AssertionError, match="into the frame"):
        validate(full_cloud(late), "lidar", ranges=ENVELOPE)
    validate(full_cloud(late), "lidar", ranges={"max_point_time_s": 1.0})


def test_a_saturated_point_timestamp_fails_even_undeclared():
    """The decoder clamps rather than wrapping, so the ceiling means a lost scan start."""
    with pytest.raises(AssertionError, match="saturated"):
        validate(full_cloud([(1.0, 0.0, 0.0, 10, 3, 7, 0xFFFFFFFF)]), "lidar")


def test_extended_point_timestamps_are_absolute_and_never_precede_the_cloud():
    message = full_cloud(HEALTHY, layout="extended")
    assert validate(message, "lidar", ranges=ENVELOPE, layout="extended")
    message.data[32:40] = struct.pack("<d", 0.5)
    with pytest.raises(AssertionError, match="precede the cloud timestamp"):
        validate(message, "lidar", ranges=ENVELOPE, layout="extended")


def test_extended_point_timestamps_still_respect_the_frame_budget():
    message = full_cloud([(1.0, 0.0, 0.0, 10, 3, 7, 900_000_000)], layout="extended")
    with pytest.raises(AssertionError, match="into the frame"):
        validate(message, "lidar", ranges=ENVELOPE, layout="extended")


@pytest.mark.parametrize("value", [float("nan"), float("inf"), -float("inf")])
def test_extended_timestamps_must_be_finite(value):
    message = full_cloud(HEALTHY, layout="extended")
    message.data = bytearray(message.data)
    field = next(field for field in message.fields if field.name == "time_stamp")
    struct.pack_into("<d", message.data, field.offset, value)
    with pytest.raises(AssertionError, match="Nonfinite point timestamp"):
        validate(message, "lidar", ranges=ENVELOPE, layout="extended")


def test_an_intensity_outside_the_reflectance_width_fails():
    message = full_cloud(HEALTHY)
    message.fields[3] = NS(name="intensity", offset=12, datatype=7, count=1)
    message.data[12:16] = struct.pack("<f", 300.0)
    with pytest.raises(AssertionError, match="intensity outside"):
        validate(message, "lidar", ranges=ENVELOPE)


def test_a_widened_intensity_must_stay_integral():
    """The aw layouts widen a uint8; a fraction means a wrong offset or scale."""
    message = full_cloud(HEALTHY)
    message.fields[3] = NS(name="intensity", offset=12, datatype=7, count=1)
    message.data[12:16] = struct.pack("<f", 12.5)
    with pytest.raises(AssertionError, match="not an integral reflectance"):
        validate(message, "lidar", ranges=ENVELOPE)
