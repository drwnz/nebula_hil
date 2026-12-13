"""Field-aware cloud validation and hashes that ignore only padding bytes."""

import hashlib
import json
import math

SIZES = {1: 1, 2: 1, 3: 2, 4: 2, 5: 4, 6: 4, 7: 4, 8: 8}
DTYPES = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}

#: nebula_core_common ReturnType spans UNKNOWN..LAST_STRONGEST.
RETURN_TYPES = frozenset(range(11))

#: add_point() widens the wire reflectance to a uint8, whatever the layout.
INTENSITY_MAX = 255

#: to_scan_relative_timestamp_ns() saturates here instead of wrapping, so a
#: point sitting on the ceiling means the scan start was lost, not that the
#: sensor really fired 4.29 s into the frame.
POINT_TIME_CLAMP_NS = 0xFFFFFFFF

#: Angle contracts differ per topic. seyond_points publishes the native radian
#: contract; aw_points_ex deliberately republishes azimuth in centidegrees.
LAYOUTS = ("native", "basic", "extended")


def column(cloud, field, data, endian):
    """One scalar field as a strided view; no per-point Python during a soak."""
    import numpy as np

    return np.ndarray(
        (cloud.height, cloud.width),
        dtype=endian + DTYPES[field.datatype],
        buffer=data,
        offset=field.offset,
        strides=(cloud.row_step, cloud.point_step),
    )


def bound(name, values, low, high):
    if values.min() < low or values.max() > high:
        raise AssertionError(
            f"{name} outside {low}..{high}: {float(values.min())}..{float(values.max())}"
        )


def check_points(cloud, data, endian, fields, layout, ranges):
    """Per-point field bounds, which a misaligned or mis-scaled field violates.

    Checks that follow from the driver's own contract always run. Checks that
    need a device envelope run only where the profile declares one, and their
    absence is reported rather than passed over.
    """
    import numpy as np

    stamp = cloud.header.stamp.sec + cloud.header.stamp.nanosec / 1e9

    def values(name):
        return column(cloud, fields[name], data, endian) if name in fields else None

    intensity = values("intensity")
    if intensity is not None:
        bound("intensity", intensity, 0, INTENSITY_MAX)
        # The aw layouts widen a uint8 reflectance into a float, so a fractional
        # value means the field was read at the wrong offset or scale.
        if fields["intensity"].datatype in (7, 8) and not np.array_equal(
            intensity, np.rint(intensity)
        ):
            raise AssertionError("Widened intensity is not an integral reflectance")

    return_type = values("return_type")
    if return_type is not None:
        unknown = {int(value) for value in np.unique(return_type)} - RETURN_TYPES
        if unknown:
            raise AssertionError(f"Return types outside the published enum: {sorted(unknown)}")

    for name, index in (("channel", "channels"), ("ring", "channels")):
        column_values = values(name)
        if column_values is not None and ranges.get(index) is not None:
            bound(name, column_values, 0, ranges[index] - 1)

    distance = values("distance")
    if distance is not None:
        if ranges.get("max_distance_m") is not None:
            bound("distance", distance, 0.0, ranges["max_distance_m"])
        # add_point() derives distance from the coordinates, so the two must agree.
        norm = np.sqrt(
            values("x").astype("f8") ** 2
            + values("y").astype("f8") ** 2
            + values("z").astype("f8") ** 2
        )
        tolerance = np.maximum(1e-3, 1e-4 * norm)
        if not np.all(np.abs(distance - norm) <= tolerance):
            raise AssertionError("distance disagrees with the published coordinates")

    point_time = values("time_stamp")
    if point_time is None:
        return
    expected_type = 8 if layout == "extended" else 6
    if fields["time_stamp"].datatype != expected_type or fields["time_stamp"].count != 1:
        raise AssertionError("Point timestamp has the wrong scalar type for its layout")
    if not np.isfinite(point_time).all():
        raise AssertionError("Nonfinite point timestamp")
    if layout == "extended":
        # The converter republishes the scan-relative offset as absolute seconds.
        offsets = point_time - stamp
        if offsets.min() < -1e-6:
            raise AssertionError("Point timestamps precede the cloud timestamp")
    else:
        if point_time.max() >= POINT_TIME_CLAMP_NS:
            raise AssertionError("Point timestamp saturated; the scan start was lost")
        offsets = point_time.astype("f8") / 1e9
    span = ranges.get("max_point_time_s")
    if span is not None and offsets.max() > span:
        raise AssertionError(
            f"Point timestamps reach {float(offsets.max()):.6f} s into the frame, past {span} s"
        )


def validate(cloud, frame_id, *, ranges=None, layout="native"):
    if cloud.header.frame_id != frame_id:
        raise AssertionError(f"Wrong frame_id: {cloud.header.frame_id!r}")
    if cloud.width * cloud.height <= 0:
        raise AssertionError("Empty point cloud")
    if cloud.row_step < cloud.width * cloud.point_step:
        raise AssertionError("row_step is smaller than the point rows")
    if len(cloud.data) != cloud.row_step * cloud.height:
        raise AssertionError("PointCloud2 data size does not match layout")
    fields = {f.name: f for f in cloud.fields}
    if len(fields) != len(cloud.fields) or not {"x", "y", "z"} <= fields.keys():
        raise AssertionError("Missing coordinates or duplicate fields")
    for field in cloud.fields:
        if field.datatype not in SIZES or field.count <= 0 or field.offset < 0:
            raise AssertionError("Invalid PointField definition")
        if field.offset + SIZES[field.datatype] * field.count > cloud.point_step:
            raise AssertionError("PointField extends beyond point_step")
    stamp = cloud.header.stamp
    if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
        raise AssertionError("Invalid cloud timestamp")
    # NumPy performs full-cloud checks without a Python loop per point during soak.
    import numpy as np

    data = memoryview(cloud.data)
    endian = ">" if cloud.is_bigendian else "<"
    for name in ("x", "y", "z", "azimuth", "elevation", "distance"):
        if name not in fields:
            continue
        field = fields[name]
        if field.datatype not in (7, 8) or field.count != 1:
            raise AssertionError(f"{name} is not a floating-point scalar")
        values = column(cloud, field, data, endian)
        if not np.isfinite(values).all():
            raise AssertionError(f"Nonfinite {name}")
        if name == "azimuth":
            # add_point() normalises azimuth to a full turn before publishing it,
            # so a negative value is a contract break, not a wrap-around.
            high = 36000.0 if layout == "extended" else 2 * math.pi
            bound(name, values, -0.01, high + 0.01)
        elif name == "elevation":
            bound(name, values, -math.pi / 2 - 0.01, math.pi / 2 + 0.01)
    check_points(cloud, data, endian, fields, layout, ranges or {})
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def digest(cloud):
    import numpy as np

    metadata = dict(
        frame=cloud.header.frame_id,
        stamp=[cloud.header.stamp.sec, cloud.header.stamp.nanosec],
        height=cloud.height,
        width=cloud.width,
        point_step=cloud.point_step,
        row_step=cloud.row_step,
        bigendian=cloud.is_bigendian,
        dense=cloud.is_dense,
        fields=[(f.name, f.offset, f.datatype, f.count) for f in cloud.fields],
    )
    result = hashlib.sha256(json.dumps(metadata, sort_keys=True).encode())
    data = memoryview(cloud.data)
    for field in cloud.fields:
        size = SIZES[field.datatype] * field.count
        values = np.ndarray(
            (cloud.height, cloud.width, size),
            dtype="u1",
            buffer=data,
            offset=field.offset,
            strides=(cloud.row_step, cloud.point_step, 1),
        )
        result.update(values.tobytes())
    return result.hexdigest()


def measure(cloud):
    """Evidence that an accepted setting changed what the sensor actually sends.

    Settings are proved from the published cloud, not from the readback that
    already agreed with the request, so a sensor that accepts a mode and ignores
    it is visible. Summaries are per cloud; combine() folds them over a run.
    """
    import numpy as np

    data = memoryview(cloud.data)
    endian = ">" if cloud.is_bigendian else "<"
    result = {"points": cloud.width * cloud.height, "return_types": set()}
    for field in cloud.fields:
        if field.count != 1 or field.name not in (
            "return_type",
            "intensity",
            "azimuth",
            "elevation",
        ):
            continue
        values = column(cloud, field, data, endian)
        if field.name == "return_type":
            result["return_types"] = {int(value) for value in np.unique(values)}
            continue
        result[field.name] = (
            float(values.min()),
            float(values.max()),
            float(values.mean()),
            int(np.unique(values).size),
        )
    return result


def combine(effect, stats):
    """Fold one cloud's measurements into the run summary, weighted by points."""
    effect["clouds"] = effect.get("clouds", 0) + 1
    effect["return_types"] = effect.get("return_types", set()) | stats["return_types"]
    weight = stats["points"]
    total = effect.get("points", 0) + weight
    for name, values in stats.items():
        if not isinstance(values, tuple):
            continue
        before = effect.get(name)
        if before is None or total == 0:
            effect[name] = values
            continue
        effect[name] = (
            min(before[0], values[0]),
            max(before[1], values[1]),
            (before[2] * effect["points"] + values[2] * weight) / total,
            # A lower bound: distinct values seen in one cloud, never summed.
            max(before[3], values[3]),
        )
    effect["points"] = total
    return effect
