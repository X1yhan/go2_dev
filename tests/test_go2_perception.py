from types import SimpleNamespace as NS

import cv2
import numpy as np
import pytest
from go2_perception.detection import detect_ball
from go2_perception.geometry import fit_plane, rot_sensor_optical, tf_matrix
from go2_perception.localization import BallLocalizer


def test_detection_chooses_largest_red_region_and_respects_area():
    image = np.zeros((100, 100, 3), dtype=np.uint8)
    assert detect_ball(image, 1) is None
    cv2.circle(image, (20, 20), 6, (0, 0, 255), -1)
    cv2.circle(image, (70, 70), 15, (0, 0, 255), -1)
    box, area = detect_ball(image, 100)
    x, y, w, h = box
    assert (x + w // 2, y + h // 2) == (70, 70)
    assert detect_ball(image, area) == (box, area)
    assert detect_ball(image, area + 1) is None


def test_geometry_maps_camera_forward_and_applies_rotation_before_translation():
    np.testing.assert_allclose(rot_sensor_optical() @ [0, 0, 1], [1, 0, 0], atol=1e-12)
    q = NS(x=0, y=0, z=2 ** -0.5, w=2 ** -0.5)
    tf = NS(transform=NS(translation=NS(x=1, y=2, z=3), rotation=q))
    np.testing.assert_allclose(tf_matrix(tf) @ [1, 0, 0, 1], [1, 3, 3, 1])


def test_plane_rejects_outliers_and_degenerate_clouds():
    points = np.random.default_rng(1).normal(size=(500, 3))
    points[:450, 2] = -0.3
    points[450:, 2] = 1.5
    normal, offset, count = fit_plane(points)
    np.testing.assert_allclose(normal, [0, 0, 1], atol=1e-12)
    assert offset == pytest.approx(0.3)
    assert count == 450
    assert fit_plane(points[:49]) is None
    assert fit_plane(np.zeros((100, 3))) is None


@pytest.mark.parametrize("prefer_ground", [True, False])
def test_localizer_priority_clipping_and_fallback(prefer_ground):
    estimator = BallLocalizer(0.15, 0.3, 20, 4, prefer_ground)
    info = NS(k=[100, 0, 50, 0, 100, 50, 0, 0, 1], width=100, height=100)
    det = NS(x_min=40, x_max=60, y_min=40, y_max=60, center_u=50, center_v=50)
    plane = (np.array([0, 0, 1]), 0.3)
    cloud = np.tile([2.0, 0, 0], (6, 1))
    position, quality, method = estimator.estimate(det, info, np.eye(4), cloud, plane)
    if prefer_ground:
        assert method == "ground" and quality == 0.9
        np.testing.assert_allclose(position, [3, 0, -0.15], atol=1e-12)
    else:
        assert method == "points" and quality == 0.5
        np.testing.assert_allclose(position, [2, 0, 0])
    assert estimator.estimate(det, info, np.eye(4), cloud[:3], None)[2] == "monocular"
    det.x_min = 0
    assert estimator.estimate(det, info, np.eye(4), cloud, plane)[2] == "monocular"
    det.y_min, det.y_max = 0, 100
    assert estimator.estimate(det, info, np.eye(4), cloud, plane) is None
