import math
import os
import struct
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))

from cloud_preview_logic import transform, xyz_from_cloud  # noqa: E402

FIELDS = [('x', 0, 7), ('y', 4, 7), ('z', 8, 7)]


def cloud(points, step=16, big=False):
    order = '>' if big else '<'
    return b''.join(struct.pack(order + 'fff', *p) + bytes(step - 12) for p in points)


def test_reads_points_and_drops_unmeasured_ones():
    data = cloud([(1, 2, 3), (math.inf, 0, 0), (4, 5, math.nan), (7, 8, 9)])
    out = xyz_from_cloud(data, FIELDS, 16, 64, 4, 1, False, 100)
    assert out.tolist() == [[1, 2, 3], [7, 8, 9]]


def test_honours_row_padding_and_byte_order():
    row = cloud([(1, 1, 1), (2, 2, 2)], big=True) + bytes(8)
    out = xyz_from_cloud(row * 2, FIELDS, 16, 40, 2, 2, True, 100)
    assert out[:, 0].tolist() == [1, 2, 1, 2]


def test_keeps_at_most_max_points():
    data = cloud([(i, 0, 0) for i in range(1000)])
    out = xyz_from_cloud(data, FIELDS, 16, 16000, 1000, 1, False, 90)
    assert len(out) <= 90
    assert out[0, 0] == 0 and out[-1, 0] > 900


def test_rejects_short_data_and_missing_fields():
    data = cloud([(1, 2, 3)])
    with pytest.raises(ValueError):
        xyz_from_cloud(data, FIELDS, 16, 32, 2, 1, False, 10)
    with pytest.raises(ValueError):
        xyz_from_cloud(data, FIELDS[:2], 16, 16, 1, 1, False, 10)


def test_transform_rotates_then_translates():
    quarter_turn = (0, 0, math.sin(math.pi / 4), math.cos(math.pi / 4))
    out = transform(np.array([[1, 0, 0]], dtype=np.float32), (0, 0, 2), quarter_turn)
    assert out[0] == pytest.approx([0, 1, 2], abs=1e-6)
