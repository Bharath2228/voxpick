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


def test_point_at_height_follows_the_line_down():
    point = BlockDetector.point_at_height((0.0, 1.0, 2.0), (0.1, 1.2, 1.0), 0.5)
    assert point == pytest.approx((0.15, 1.3))


def test_point_at_height_is_none_when_looking_away_or_level():
    assert BlockDetector.point_at_height((0.0, 0.0, 2.0), (0.0, 0.0, 3.0), 0.5) is None
    assert BlockDetector.point_at_height((0.0, 0.0, 2.0), (1.0, 0.0, 2.0), 0.5) is None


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
