import pytest
import numpy as np
import cv2

from arduinobot_vision.block_detector import BlockDetector


CAMERA_MATRIX = [200.0, 0.0, 320.0, 0.0, 200.0, 240.0, 0.0, 0.0, 1.0]


def test_pixel_to_ray_in_picture_middle_points_straight_ahead():
    assert BlockDetector.pixel_to_ray(319.5, 239.5, CAMERA_MATRIX) == (0.0, 0.0, 1.0)


def test_pixel_to_ray_off_center():
    ray = BlockDetector.pixel_to_ray(419.5, 189.5, CAMERA_MATRIX)
    assert ray == pytest.approx((0.5, -0.25, 1.0))


def test_find_centroids_detects_synthetic_square():
    detector = BlockDetector()

    image = np.full((100, 100, 3), (60, 50, 50), dtype=np.uint8)
    cv2.rectangle(image, (20, 30), (40, 50), (5, 200, 200), -1)

    lower, upper = detector.red_ranges[0]
    centroids = detector.find_centroids(image, lower, upper)

    assert len(centroids) == 1
    assert centroids[0] == pytest.approx((30, 40), abs=1)


def test_find_centroids_is_empty_when_no_match():
    detector = BlockDetector()

    image = np.full((100, 100, 3), (60, 50, 50), dtype=np.uint8)

    lower, upper = detector.red_ranges[0]
    centroids = detector.find_centroids(image, lower, upper)

    assert centroids == []


def test_detect_colors_finds_both():
    detector = BlockDetector()

    image = np.full((100, 100, 3), (60, 50, 50), dtype=np.uint8)
    cv2.rectangle(image, (10, 10), (30, 30), (5, 200, 200), -1)
    cv2.rectangle(image, (60, 60), (80, 80), (115, 200, 200), -1)

    result = detector.detect_colors(image)

    assert len(result['red']) == 1
    assert result['red'][0] == pytest.approx((20, 20), abs=1)
    assert len(result['blue']) == 1
    assert result['blue'][0] == pytest.approx((70, 70), abs=1)


def test_detect_colors_missing_color_is_empty():
    detector = BlockDetector()

    image = np.full((100, 100, 3), (60, 50, 50), dtype=np.uint8)
    cv2.rectangle(image, (10, 10), (30, 30), (5, 200, 200), -1)

    result = detector.detect_colors(image)

    assert len(result['red']) == 1
    assert result['red'][0] == pytest.approx((20, 20), abs=1)
    assert result['blue'] == []


def camera_looking_down(height):
    rotation = [[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]]
    return rotation, (0.0, 0.0, height)


def square_contour(u, v, size):
    return np.array([[[u, v]], [[u + size, v]], [[u + size, v + size]], [[u, v + size]]])


def test_measure_top_ignores_the_side_of_the_block():
    depth = np.full((480, 640), 1.6, dtype=np.float32)
    depth[230:251, 310:331] = 1.5
    # The outline is 5 pixels wider than the top on one side
    contour = np.array([[[310, 230]], [[335, 230]], [[335, 250]], [[310, 250]]])

    x, y, z = BlockDetector.measure_top(contour, depth, CAMERA_MATRIX, *camera_looking_down(2.0))

    assert z == pytest.approx(0.5)
    assert (x, y) == pytest.approx((0.0, 0.0), abs=0.01)


def test_measure_top_skips_missing_depth():
    depth = np.full((480, 640), np.inf, dtype=np.float32)
    contour = square_contour(310, 230, 20)
    camera = camera_looking_down(2.0)
    assert BlockDetector.measure_top(contour, depth, CAMERA_MATRIX, *camera) is None

    depth[235:240, 310:331] = 1.5
    top = BlockDetector.measure_top(contour, depth, CAMERA_MATRIX, *camera)
    assert top[2] == pytest.approx(0.5)


def test_measure_top_is_not_biased_by_noise():
    noise = np.random.default_rng(0).normal(0.0, 0.01, (480, 640))
    depth = (1.5 + noise).astype(np.float32)
    camera = camera_looking_down(2.0)
    top = BlockDetector.measure_top(square_contour(310, 230, 20), depth, CAMERA_MATRIX, *camera)
    assert top[2] == pytest.approx(0.5, abs=0.002)


def test_uncovered_drops_the_lower_block_of_a_stack():
    lower = ('red', (0.30, 1.50, 0.48))
    upper = ('blue', (0.33, 1.50, 0.60))
    beside = ('green', (0.45, 1.50, 0.50))
    assert BlockDetector.uncovered([lower, upper, beside]) == [upper, beside]


def test_uncovered_keeps_neighbors_of_equal_height():
    blocks = [('red', (0.30, 1.50, 0.50)), ('red', (0.36, 1.50, 0.49))]
    assert BlockDetector.uncovered(blocks) == blocks
