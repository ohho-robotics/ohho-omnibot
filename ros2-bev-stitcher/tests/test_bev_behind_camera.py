"""Saved calibration in auto mode, and no pixels drawn behind the camera."""

import importlib
import os
import sys
import types

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from ros2_bev_stitcher.bev_ipm import (
    compute_ipm_homographies_for_cameras,
    in_front_of_camera_mask,
    save_homography_npz,
)

NAMES = ["front", "rear", "left", "right"]
CANVAS = 800
CENTRE = 400
PPM = 80.0

# Canvas pixel of each default camera, and its look direction on the canvas
CAMERAS = {
    "front": ((CENTRE, CENTRE - 0.24 * PPM), (0, -1)),
    "rear": ((CENTRE, CENTRE + 0.24 * PPM), (0, 1)),
    "left": ((CENTRE - 0.17 * PPM, CENTRE), (-1, 0)),
    "right": ((CENTRE + 0.17 * PPM, CENTRE), (1, 0)),
}


def _behind(name):
    """Canvas pixels behind the vertical plane through a default camera."""
    (cam_x, cam_y), (dx, dy) = CAMERAS[name]
    ys, xs = np.mgrid[0:CANVAS, 0:CANVAS]
    return (xs - cam_x) * dx + (ys - cam_y) * dy < 0


# ── Pure mask ─────────────────────────────────────────────────────────────────


def test_pixel_above_horizon_lands_behind_and_is_masked():
    """The reported case: front camera, image row 60 → canvas y 439."""
    H = compute_ipm_homographies_for_cameras(["front"])["front"]
    x, y, w = H @ [320.0, 60.0, 1.0]
    assert round(y / w) == 439
    assert not in_front_of_camera_mask(H, CANVAS)[round(y / w), round(x / w)]


@pytest.mark.parametrize("name", NAMES)
@pytest.mark.parametrize("scale", [1.0, -1.0, 1e-3, -50.0])
def test_mask_matches_depth_for_any_homography_scale(name, scale):
    H = compute_ipm_homographies_for_cameras([name])[name]
    # Unscaled, inv(H) maps a canvas pixel to (u*depth, v*depth, depth).
    ys, xs = np.mgrid[0:CANVAS, 0:CANVAS]
    row = np.linalg.inv(H)[2]
    depth = row[0] * xs + row[1] * ys + row[2]
    clear = np.abs(depth) > 1e-6
    mask = in_front_of_camera_mask(H * scale, CANVAS)
    assert np.array_equal(mask[clear], (depth > 0)[clear])


@pytest.mark.parametrize("name", NAMES)
def test_mask_works_for_point_fitted_homography(name):
    """A checkerboard .npz holds findHomography output, normalised to H[2,2]=1."""
    H = compute_ipm_homographies_for_cameras([name])[name]
    img = np.array([[200, 300], [440, 300], [440, 440], [200, 440]], dtype=np.float64)
    ground = cv2.perspectiveTransform(img[np.newaxis], H)[0]
    fitted, _ = cv2.findHomography(img, ground)
    differs = in_front_of_camera_mask(fitted, CANVAS) != in_front_of_camera_mask(
        H, CANVAS
    )
    assert differs.mean() < 0.002  # only the boundary line may move


def test_tiled_fallback_is_not_masked():
    H = np.array([[0.625, 0, 400], [0, 0.83, 400], [0, 0, 1]])
    assert in_front_of_camera_mask(H, CANVAS).all()


# ── Nodes, with ROS stubbed ───────────────────────────────────────────────────


class _Logger:
    def __getattr__(self, _level):
        return lambda *args, **kwargs: None


class _FakeNode:
    overrides: dict = {}

    def __init__(self, _name):
        self._values = {}

    def declare_parameter(self, name, default):
        self._values[name] = self.overrides.get(name, default)

    def get_parameter(self, name):
        return types.SimpleNamespace(value=self._values[name])

    def set_parameters(self, params):
        for p in params:
            self._values[p.name] = p.value

    def get_logger(self):
        return _Logger()

    def get_clock(self):
        stamp = types.SimpleNamespace(to_msg=lambda: None)
        return types.SimpleNamespace(now=lambda: stamp)

    def create_subscription(self, *args):
        pass

    def create_timer(self, *args):
        pass

    def create_publisher(self, *args):
        self.published = []
        return types.SimpleNamespace(publish=self.published.append)


class _FakeParameter:
    Type = types.SimpleNamespace(DOUBLE=0, DOUBLE_ARRAY=1)

    def __init__(self, name, _type, value):
        self.name, self.value = name, value


class _FakeBridge:
    def cv2_to_imgmsg(self, img, encoding):
        return types.SimpleNamespace(data=img, header=None)


def _header():
    return types.SimpleNamespace(stamp=None, frame_id="")


@pytest.fixture
def load(monkeypatch):
    """Import a node module against stub ROS packages, then forget it."""
    stubs = {
        "rclpy": {},
        "rclpy.node": {"Node": _FakeNode},
        "rclpy.parameter": {"Parameter": _FakeParameter},
        "sensor_msgs": {},
        "sensor_msgs.msg": {"Image": object, "CameraInfo": object},
        "std_msgs": {},
        "std_msgs.msg": {"Header": _header},
        "cv_bridge": {"CvBridge": _FakeBridge},
    }
    for name, attrs in stubs.items():
        module = types.ModuleType(name)
        module.__dict__.update(attrs)
        monkeypatch.setitem(sys.modules, name, module)
    monkeypatch.setitem(sys.modules, "tf2_ros", None)  # import raises ImportError

    loaded = []

    def _load(module_name):
        full = f"ros2_bev_stitcher.{module_name}"
        sys.modules.pop(full, None)
        loaded.append(full)
        return importlib.import_module(full)

    yield _load
    for full in loaded:
        sys.modules.pop(full, None)


def _stitcher(load, monkeypatch, cal_file, **overrides):
    monkeypatch.setattr(
        _FakeNode, "overrides", {"calibration_file": str(cal_file), **overrides}
    )
    return load("bev_stitcher_node").BevStitcherNode()


def _send_camera_info(node):
    msg = types.SimpleNamespace(k=[500.0, 0, 310.0, 0, 500.0, 250.0, 0, 0, 1])
    for name in NAMES:
        node._camera_info_cb(msg, name)


def test_auto_keeps_saved_calibration_when_camera_info_arrives(
    load, monkeypatch, tmp_path
):
    saved = compute_ipm_homographies_for_cameras(NAMES, pixels_per_meter=100.0)
    path = save_homography_npz(str(tmp_path / "cal.npz"), saved)
    node = _stitcher(load, monkeypatch, path)
    weights = node._blend_weights

    _send_camera_info(node)

    for name in NAMES:
        assert np.array_equal(node._homographies[name], saved[name])
    assert node._blend_weights is weights


@pytest.mark.parametrize("mode", ["auto", "ipm"])
def test_camera_info_still_refreshes_computed_geometry(
    load, monkeypatch, tmp_path, mode
):
    node = _stitcher(load, monkeypatch, tmp_path / "none.npz", calibration_mode=mode)
    _send_camera_info(node)
    expected = compute_ipm_homographies_for_cameras(
        NAMES, intrinsics={"fx": 500.0, "fy": 500.0, "cx": 310.0, "cy": 250.0}
    )
    for name in NAMES:
        assert np.allclose(node._homographies[name], expected[name])


@pytest.mark.parametrize("name", NAMES)
def test_stitched_image_has_nothing_behind_the_camera(
    load, monkeypatch, tmp_path, name
):
    node = _stitcher(load, monkeypatch, tmp_path / "none.npz")
    node._images[name] = np.full((480, 640, 3), 200, dtype=np.uint8)
    node._timer_cb()

    out = node.published[0].data
    behind = _behind(name)
    assert not out[behind].any()
    assert (out[~behind] > 0).any()
    assert not node._blend_weights[name][behind].any()


@pytest.mark.parametrize("name", NAMES)
def test_cal_ui_preview_has_nothing_behind_the_camera(load, name):
    ui_cls = load("bev_cal_ui").BevCalUI
    ui = ui_cls.__new__(ui_cls)  # __init__ opens windows
    ui._names, ui._canvas = [name], CANVAS
    ui._src_w, ui._src_h = 640, 480
    ui._images = {name: np.full((480, 640, 3), 200, dtype=np.uint8)}
    ui._dirty, ui._blend_weights = False, None
    ui._compute_homographies = lambda: compute_ipm_homographies_for_cameras([name])

    out = ui._render_bev()
    behind = _behind(name)
    assert not out[behind].any()
    assert (out[~behind] > 0).any()
