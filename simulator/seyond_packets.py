"""Seyond wire-format packet construction, mirroring seyond_packet.hpp exactly.

Struct sizes are asserted against the static_asserts in the C++ header, so a
layout drift in either direction fails loudly rather than producing packets the
decoder silently rejects.
"""

import struct
import time

MAGIC = 0x176A

# Item type codes (seyond_decoder.cpp)
ITEM_SPHERE = 1  # FalconK
ITEM_ROBINW_SPHERE = 7
ITEM_ROBINW_COMPACT = 13
ITEM_ROBINELITE_COMPACT = 16  # Robin E1X, the vendor's Robin Elite
ITEM_ROBINE2X_COMPACT = 19

#: Protocol major versions: 1 carries the short (Falcon) header, later ones the full header.
PROTOCOL_V1 = 1
PROTOCOL_CURRENT = 4
ITEM_HUMMINGBIRD_COMPACT = 22

SIZEOF_COMMON = 26
SIZEOF_DATA_PACKET = 70
SIZEOF_FALCON_PACKET = 54
SIZEOF_BLOCK = 33
SIZEOF_BLOCK_DUAL = 49
SIZEOF_EN_BLOCK = 50
SIZEOF_EN_BLOCK_DUAL = 82
SIZEOF_CO_BLOCK_HEADER = 10
SIZEOF_CO_BLOCK = 42  # header + 8 single-return points
SIZEOF_CO_BLOCK_DUAL = 74  # header + 16 dual-return points

#: anglehv table geometry, mirroring seyond_decoder.cpp.
ANGLEHV_SUBHEADER = 10
POLYGON_MAX_FACETS = 4
POLYGON_TABLE_SIZE = 65
POLYGON_MIN_ANGLE = -8192
MAX_RECEIVER_IN_SET = 8
HUMMINGBIRD_TABLE_WIDTH = 256
HUMMINGBIRD_TABLE_HEIGHT = 192
UNITS_PER_DEGREE = 32768.0 / 180.0

#: anglehv wrapper packet types the driver's normalize_angle_hv_table() accepts.
ANGLEHV_TYPE_ROBINW = 100
ANGLEHV_TYPE_ROBINE1X = 101
ANGLEHV_TYPE_HUMMINGBIRD = 103
ANGLEHV_TYPE_ROBINE2X = 104


def _crc32c_table():
    table = []
    for i in range(256):
        crc = i
        for _ in range(8):
            crc = (crc >> 1) ^ (0x82F63B78 if crc & 1 else 0)
        table.append(crc)
    return table


_TABLE = _crc32c_table()

#: Checksum skips its own field: offsetof(checksum)=6 .. offsetof(size)=10.
_SKIP_LO, _SKIP_HI = 6, 10


def checksum(data, size):
    """CRC-32C over the first `size` bytes, excluding the checksum field itself."""
    crc = 0xFFFFFFFF
    for i in range(size):
        if _SKIP_LO <= i < _SKIP_HI:
            continue
        crc = _TABLE[(crc ^ data[i]) & 0xFF] ^ (crc >> 8)
    return crc ^ 0xFFFFFFFF


def pack_bits(fields, total_bits):
    """Pack (value, width, signed) LSB-first, as little-endian packed bitfields do."""
    acc, shift = 0, 0
    for value, width, signed in fields:
        mask = (1 << width) - 1
        if signed:
            value &= mask
        elif not 0 <= value <= mask:
            raise ValueError(f"value {value} does not fit {width} unsigned bits")
        acc |= (value & mask) << shift
        shift += width
    if shift != total_bits:
        raise ValueError(f"packed {shift} bits, expected {total_bits}")
    return acc.to_bytes(total_bits // 8, "little")


def common_header(
    size,
    ts_start_us,
    *,
    sync_type=0,
    lidar_type=0,
    status=0,
    mode=0,
    seq=0,
    major=PROTOCOL_CURRENT,
):
    """SeyondPacketCommon; checksum is zero here and patched in by finalise().

    The decoder sizes the data header from ``major``: protocol 1 means the short
    header, any later version the full one.
    """
    out = struct.pack(
        "<HBBHII", MAGIC, major, 0, seq & 0xFFFF, 0, size
    )  # magic, major, minor, fw_seq, checksum, size
    out += struct.pack("<BB", (0 & 0x0F) | ((sync_type & 0x0F) << 4), lidar_type)
    out += struct.pack("<d", ts_start_us)
    out += struct.pack("<BB", mode, status)
    assert len(out) == SIZEOF_COMMON, len(out)
    return out


def flags_word(
    *, multi_return_mode, first_sub_frame, last_sub_frame, use_reflectance=0, long_distance=0
):
    return pack_bits(
        [
            (0, 1, False),  # scanner_direction
            (use_reflectance, 1, False),
            (multi_return_mode, 3, False),
            (0, 2, False),  # confidence_level
            (1 if last_sub_frame else 0, 1, False),
            (1 if last_sub_frame else 0, 1, False),  # is_last_sequence
            (0, 1, False),  # has_tail
            (1, 1, False),  # frame_sync_locked
            (1 if first_sub_frame else 0, 1, False),
            (0, 1, False),  # last_four_channel
            (long_distance, 1, False),
            (0, 2, False),  # reserved_flag
        ],
        16,
    )


def data_packet_header(
    *,
    falcon,
    idx,
    sub_idx,
    item_type,
    item_number,
    item_size,
    multi_return_mode,
    first_sub_frame,
    last_sub_frame,
    roi_h=0,
    roi_v=0,
    use_reflectance=0,
):
    """Everything after SeyondPacketCommon, for the Falcon or the standard layout."""
    out = struct.pack("<QHH", idx, sub_idx, 0)  # idx, sub_idx, sub_seq
    out += struct.pack("<I", (item_type & 0xFF) | ((item_number & 0xFFFFFF) << 8))
    out += struct.pack("<H", item_size)
    out += struct.pack("<I", 0)  # topic
    out += flags_word(
        multi_return_mode=multi_return_mode,
        first_sub_frame=first_sub_frame,
        last_sub_frame=last_sub_frame,
        use_reflectance=use_reflectance,
    )
    out += struct.pack("<hh", roi_h, roi_v)
    if not falcon:
        out += struct.pack("<IIII", 0, 0, 0, 0)  # extend_reserved[4]
    expected = (SIZEOF_FALCON_PACKET if falcon else SIZEOF_DATA_PACKET) - SIZEOF_COMMON
    assert len(out) == expected, (len(out), expected)
    return out


def block_header(h_angle, v_angle, ts_10us, scan_idx, scan_id, facet=0):
    """SeyondBlockHeader, 17 bytes: 8 fixed + a 72-bit packed bitfield."""
    out = struct.pack("<hhHH", h_angle, v_angle, ts_10us, scan_idx)
    out += pack_bits(
        [
            (scan_id, 9, False),
            (0, 9, True),  # h_angle_diff_1
            (0, 10, True),
            (0, 11, True),
            (0, 8, True),  # v_angle_diff_1
            (0, 9, True),
            (0, 9, True),
            (0, 2, False),  # in_roi
            (facet, 3, False),
            (0, 2, False),  # reserved_flags
        ],
        72,
    )
    assert len(out) == 17, len(out)
    return out


def channel_point(radius, refl, second_return=0, point_type=0, elongation=0):
    """SeyondChannelPoint, 4 bytes. radius unit is 1/200 m in normal mode."""
    return pack_bits(
        [
            (radius, 17, False),
            (refl, 8, False),
            (second_return, 1, False),
            (point_type, 2, False),
            (elongation, 4, False),
        ],
        32,
    )


def en_block_header(h_angle, v_angle, ts_10us, scan_idx, scan_id, facet=0):
    """SeyondEnBlockHeader, 18 bytes."""
    out = struct.pack("<hhH", h_angle, v_angle, ts_10us)
    out += pack_bits(
        [
            (0, 11, True),  # h_angle_diff_1
            (0, 11, True),
            (0, 12, True),
            (0, 10, True),  # v_angle_diff_1
            (0, 10, True),
            (0, 10, True),
        ],
        64,
    )
    out += struct.pack("<H", scan_idx)
    out += pack_bits([(scan_id, 9, False), (0, 2, False), (facet, 3, False), (0, 2, False)], 16)
    assert len(out) == 18, len(out)
    return out


def en_channel_point(radius, reflectance, intensity, second_return=0, point_type=0, firing=1):
    """SeyondEnChannelPoint, 8 bytes. radius unit is 1/400 m."""
    out = struct.pack("<HH", reflectance, intensity)
    out += pack_bits(
        [
            (0, 7, False),  # elongation
            (second_return, 1, False),
            (radius, 19, False),
            (point_type, 2, False),
            (firing, 1, False),
            (0, 2, False),
        ],
        32,
    )
    assert len(out) == 8, len(out)
    return out


def co_block_header(p_angle, g_angle, ts_10us, scan_idx, scan_id, facet=0, in_roi=0):
    """SeyondCoBlockHeader, 10 bytes. Compact blocks carry encoder angles only."""
    out = struct.pack("<hhHH", p_angle, g_angle, ts_10us, scan_idx)
    out += pack_bits(
        [(scan_id, 9, False), (in_roi, 2, False), (facet, 3, False), (0, 2, False)], 16
    )
    assert len(out) == SIZEOF_CO_BLOCK_HEADER, len(out)
    return out


def co_channel_point(radius, refl, second_return=0, firing=1):
    """SeyondCoChannelPoint, 4 bytes. radius unit is 1/400 m, refl is 12-bit."""
    out = pack_bits(
        [
            (refl, 12, False),
            (radius, 18, False),
            (second_return, 1, False),
            (firing, 1, False),
        ],
        32,
    )
    assert len(out) == 4, len(out)
    return out


def _angle_units(degrees):
    return max(-32768, min(32767, int(degrees * UNITS_PER_DEGREE)))


def anglehv_table(sets, *, packet_type, hummingbird=False):
    """A plausible anglehv calibration blob, in the wrapped form the sensor serves.

    The driver strips a SeyondDataPacketHeader (normalize_angle_hv_table) and the
    decoder then skips ANGLEHV_SUBHEADER bytes before reinterpreting the rest as
    AngleHV[...]. Angles are laid out so every entry falls inside the compact
    field-of-view gate, which silently drops out-of-range beams.
    """
    body = bytearray(b"\x00" * ANGLEHV_SUBHEADER)
    if hummingbird:
        for row in range(HUMMINGBIRD_TABLE_HEIGHT):
            v = _angle_units(-20.0 + 40.0 * row / (HUMMINGBIRD_TABLE_HEIGHT - 1))
            for col in range(HUMMINGBIRD_TABLE_WIDTH):
                h = _angle_units(-60.0 + 120.0 * col / (HUMMINGBIRD_TABLE_WIDTH - 1))
                body += struct.pack("<hh", v, h)
    else:
        for _facet in range(POLYGON_MAX_FACETS):
            for step in range(POLYGON_TABLE_SIZE):
                # The parser interpolates between adjacent encoder steps, so the
                # sweep must be monotonic across the table's horizontal axis.
                h = _angle_units(-50.0 + 100.0 * step / (POLYGON_TABLE_SIZE - 1))
                for set_index in range(sets):
                    for receiver in range(MAX_RECEIVER_IN_SET):
                        v = _angle_units(-12.0 + 1.5 * receiver + 0.1 * set_index)
                        body += struct.pack("<hh", v, h)

    size = SIZEOF_DATA_PACKET + len(body)
    header = common_header(size, time.time() * 1e6) + data_packet_header(
        falcon=False,
        idx=0,
        sub_idx=0,
        item_type=packet_type,
        item_number=1,
        item_size=min(0xFFFF, len(body)),
        multi_return_mode=1,
        first_sub_frame=True,
        last_sub_frame=True,
    )
    assert len(header) == SIZEOF_DATA_PACKET, len(header)
    blob = bytearray(header + bytes(body))
    struct.pack_into("<I", blob, 10, size)
    struct.pack_into("<I", blob, 6, checksum(blob, size))
    return bytes(blob)


def finalise(packet):
    """Patch size and checksum so seyond_packet_is_valid() accepts the packet."""
    buf = bytearray(packet)
    struct.pack_into("<I", buf, 10, len(buf))
    struct.pack_into("<I", buf, 6, checksum(buf, len(buf)))
    return bytes(buf)
