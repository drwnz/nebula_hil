import struct
from copy import deepcopy
from types import SimpleNamespace as NS

import pytest

from nebula_hil.clouds import digest, validate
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


def test_radians():
    message = cloud()
    message.fields.append(NS(name="azimuth", offset=12, datatype=7, count=1))
    message.data[12:16] = struct.pack("<f", 90)
    with pytest.raises(AssertionError, match="radian"):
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
    probe._cloud("seyond_points", cloud())
    assert probe.counts["seyond_points"] == 1 and len(probe.hashes) == 1
    probe.expected_hashes = ["incorrect", "incorrect"]
    probe._cloud("seyond_points", cloud())
    assert "differs" in probe.errors[0]
