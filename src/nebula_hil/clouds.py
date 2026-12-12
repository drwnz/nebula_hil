"""Field-aware cloud validation and hashes that ignore only padding bytes."""

import hashlib
import json
import math

SIZES = {1: 1, 2: 1, 3: 2, 4: 2, 5: 4, 6: 4, 7: 4, 8: 8}
DTYPES = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}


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


def validate(cloud, frame_id):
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
    for name in ("x", "y", "z", "azimuth", "elevation"):
        if name not in fields:
            continue
        field = fields[name]
        if field.datatype not in (7, 8) or field.count != 1:
            raise AssertionError(f"{name} is not a floating-point scalar")
        values = column(cloud, field, data, endian)
        if not np.isfinite(values).all():
            raise AssertionError(f"Nonfinite {name}")
        # Only native Seyond fields are angularly constrained by the caller.
        if name in ("azimuth", "elevation") and np.abs(values).max() > 2 * math.pi + 0.01:
            raise AssertionError(f"{name} is outside the native radian contract")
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
