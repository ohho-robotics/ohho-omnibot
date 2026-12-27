"""
Shrink a depth cloud so it can be shown in a browser.

Pure functions only, so they can be tested without ROS.
"""

import math

import numpy as np

_FLOAT32 = 7


def xyz_from_cloud(data, fields, point_step, row_step, width, height, is_bigendian,
                   max_points):
    """
    Return up to max_points finite xyz points as an (N, 3) float32 array.

    fields is an iterable of (name, offset, datatype). Raises ValueError when
    x, y or z is missing or is not float32, or when the data is too short.
    """
    offsets = {name: (offset, datatype) for name, offset, datatype in fields}
    for axis in 'xyz':
        if axis not in offsets or offsets[axis][1] != _FLOAT32:
            raise ValueError(f'cloud has no float32 field {axis}')
    count = width * height
    if count == 0 or max_points <= 0:
        return np.empty((0, 3), dtype=np.float32)
    raw = np.frombuffer(data, dtype=np.uint8)
    if point_step <= 0 or raw.size < (height - 1) * row_step + width * point_step:
        raise ValueError('cloud data is shorter than its header says')

    # Take every n-th point, evenly across the whole image.
    stride = max(1, math.ceil(count / max_points))
    index = np.arange(0, count, stride)
    starts = (index // width) * row_step + (index % width) * point_step

    kind = '>f4' if is_bigendian else '<f4'
    columns = []
    for axis in 'xyz':
        at = starts + offsets[axis][0]
        cells = raw[at[:, None] + np.arange(4)]
        columns.append(cells.reshape(-1).view(kind).astype(np.float32))
    points = np.stack(columns, axis=1)
    return points[np.isfinite(points).all(axis=1)]


def transform(points, translation, rotation):
    """Apply a rigid transform. rotation is a quaternion (x, y, z, w)."""
    x, y, z, w = rotation
    matrix = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float32)
    return points @ matrix.T + np.asarray(translation, dtype=np.float32)
