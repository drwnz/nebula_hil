import struct

import pytest

from nebula_hil.capture import MAGIC, MAX_RECORD, Capture, records


def test_roundtrip_and_limit(tmp_path):
    path = tmp_path / "data"
    writer = Capture(path, len(MAGIC) + 9)
    writer.add(b"abc")
    writer.add(b"too big")
    writer.add(b"x")
    writer.close()
    assert writer.full and writer.records == 1
    assert list(records(path, 100)) == [b"abc"]
    assert path.stat().st_size <= len(MAGIC) + 9


@pytest.mark.parametrize(
    "payload",
    [
        b"wrong",
        MAGIC + b"x",
        MAGIC + struct.pack("!I", 0),
        MAGIC + struct.pack("!I", MAX_RECORD + 1),
        MAGIC + struct.pack("!I", 5) + b"x",
    ],
)
def test_malformed(tmp_path, payload):
    path = tmp_path / "data"
    path.write_bytes(payload)
    with pytest.raises(ValueError):
        list(records(path, MAX_RECORD * 2))


def test_reader_budget(tmp_path):
    path = tmp_path / "data"
    path.write_bytes(MAGIC + struct.pack("!I", 4) + b"data")
    with pytest.raises(ValueError):
        list(records(path, len(MAGIC) + 4))
