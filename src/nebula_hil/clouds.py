"""Field-aware cloud validation and hashes that ignore only padding bytes."""

import hashlib
import json
import math

SIZES = {1: 1, 2: 1, 3: 2, 4: 2, 5: 4, 6: 4, 7: 4, 8: 8}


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
        values = np.ndarray(
            (cloud.height, cloud.width),
            dtype=endian + ("f4" if field.datatype == 7 else "f8"),
            buffer=data,
            offset=field.offset,
            strides=(cloud.row_step, cloud.point_step),
        )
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
