import itertools
import math

from arduinobot_vision.products import (
    footprint_radius, measure_product, PRODUCTS, resting_pose, top_corners)
import numpy as np
import pytest


def corners(product, position, quaternion):
    """Corners of the box around a product, in the world."""
    width, depth, height = PRODUCTS[product]
    x, y, z, w = quaternion
    rotation = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    local = np.array(list(itertools.product(
        (-width / 2, width / 2), (-depth / 2, depth / 2), (0, height))))
    return local @ rotation.T + np.array(position)


@pytest.mark.parametrize('product', PRODUCTS)
@pytest.mark.parametrize('side', [None, 0.0, math.pi / 2, math.pi, -math.pi / 2])
@pytest.mark.parametrize('yaw', [0.0, 0.7, -2.5])
def test_product_rests_on_the_table_around_its_spot(product, side, yaw):
    points = corners(product, *resting_pose(product, 0.3, 1.2, 0.4, yaw, side))
    middle = points.mean(axis=0)

    assert points[:, 2].min() == pytest.approx(0.4, abs=1e-6)
    assert middle[:2] == pytest.approx([0.3, 1.2], abs=1e-6)
    height = PRODUCTS[product][2]
    assert (points[:, 2].max() - 0.4 == pytest.approx(height)) == (side is None)
    if product != 'coffee_can':
        reach = np.hypot(*(points[:, :2] - middle[:2]).T).max()
        assert reach <= footprint_radius(product, side is not None) + 1e-6


@pytest.mark.parametrize('product', PRODUCTS)
@pytest.mark.parametrize('side', [None, 0.0, math.pi / 2, math.pi, -math.pi / 2])
@pytest.mark.parametrize('yaw', [0.0, 0.7, -2.5])
def test_top_corners_match_the_product(product, side, yaw):
    if product == 'coffee_can' and side is None:
        yaw = 0.0  # it is round
    points = corners(product, *resting_pose(product, 0.3, 1.2, 0.4, yaw, side))
    top = points[points[:, 2] > points[:, 2].max() - 1e-6]
    expected = np.array(top_corners(product, 0.3, 1.2, 0.4, yaw, side))

    assert len(top) == 4
    for corner in expected:
        assert np.linalg.norm(top - corner, axis=1).min() < 1e-6


K = [935.0, 0.0, 640.0, 0.0, 935.0, 480.0, 0.0, 0.0, 1.0]
CAMERA = np.array([0.0, 1.3, 2.2])
# Looks straight down, with the robot on the right of the picture
ROTATION = np.array([[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])


def seen(product, x, y, yaw, side, height=None):
    """Return the corners in the picture and a depth image of a flat top at that height."""
    top = np.array(top_corners(product, x, y, 0.4, yaw, side))
    depth = np.full((960, 1280), CAMERA[2] - (height or top[0, 2]), np.float32)
    rays = (top - CAMERA) @ ROTATION
    return rays[:, :2] / rays[:, 2:] * 935.0 + (640.0, 480.0), depth


@pytest.mark.parametrize('product', PRODUCTS)
@pytest.mark.parametrize('side', [None, 0.0, math.pi / 2])
@pytest.mark.parametrize('yaw', [0.0, 0.7, -2.5])
def test_measures_position_and_closing_angle(product, side, yaw):
    pixels, depth = seen(product, 0.3, 1.2, yaw, side)
    top = np.array(top_corners(product, 0.3, 1.2, 0.4, yaw, side))
    position, angle = measure_product(product, pixels, depth, K, ROTATION, CAMERA, 0.4)

    assert position == pytest.approx([0.3, 1.2, top[0, 2]], abs=1e-3)
    across = np.ptp(top[:, :2] @ [math.cos(angle), math.sin(angle)])
    assert across == pytest.approx(
        min(np.linalg.norm(top[1] - top[0]), np.linalg.norm(top[2] - top[1])), abs=1e-3)


def test_leaves_out_products_under_the_arm():
    pixels, depth = seen('tea_box', 0.3, 1.2, 0.0, None)
    column = int(pixels[:, 0].min() + 0.2 * np.ptp(pixels[:, 0]))
    depth[:, :column] = 1.0
    assert measure_product('tea_box', pixels, depth, K, ROTATION, CAMERA, 0.4) is None


def test_leaves_out_products_of_the_wrong_height():
    pixels, depth = seen('tea_box', 0.3, 1.2, 0.0, None, height=0.8)
    assert measure_product('tea_box', pixels, depth, K, ROTATION, CAMERA, 0.4) is None
