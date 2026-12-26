import cv2
import numpy as np


class BlockDetector:
    def __init__(
        self,
        red_ranges=None,
        blue_range=None,
        green_range=None,
        yellow_range=None,
        min_contour_area=50,
        max_contour_area=600,
    ):
        self.red_ranges = red_ranges or (
            (np.array([0, 100, 100]), np.array([10, 255, 255])),
            (np.array([170, 100, 100]), np.array([180, 255, 255])),
        )
        self.blue_range = blue_range or (np.array([100, 100, 100]), np.array([130, 255, 255]))
        self.green_range = green_range or (np.array([40, 100, 100]), np.array([80, 255, 255]))
        self.yellow_range = yellow_range or (np.array([20, 100, 100]), np.array([35, 255, 255]))

        self.min_contour_area = min_contour_area
        self.max_contour_area = max_contour_area

    def find_centroids(self, hsv, lower, upper):
        mask = cv2.inRange(hsv, lower, upper)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        centroids = []
        for contour in contours:
            area = cv2.contourArea(contour)
            if area < self.min_contour_area or area > self.max_contour_area:
                continue
            moments = cv2.moments(contour)
            if moments['m00'] == 0:
                continue
            centroids.append((moments['m10'] / moments['m00'], moments['m01'] / moments['m00']))

        return centroids

    def detect_colors(self, hsv):
        red_centroids = (
            self.find_centroids(hsv, *self.red_ranges[0])
            + self.find_centroids(hsv, *self.red_ranges[1])
        )
        blue_centroids = self.find_centroids(hsv, *self.blue_range)
        green_centroids = self.find_centroids(hsv, *self.green_range)
        yellow_centroids = self.find_centroids(hsv, *self.yellow_range)
        return {
            'red': red_centroids,
            'blue': blue_centroids,
            'green': green_centroids,
            'yellow': yellow_centroids,
        }

    @staticmethod
    def pixel_to_ray(u, v, k):
        """Direction in which the camera sees pixel (u, v); k is the matrix from CameraInfo."""
        # Pixel 0 covers 0 to 1 in the camera's coordinates, so its middle is at 0.5
        return (u + 0.5 - k[2]) / k[0], (v + 0.5 - k[5]) / k[4], 1.0

    @staticmethod
    def point_at_height(origin, through, height):
        """Where the line from origin through another point reaches a height, or None."""
        dx, dy, dz = (b - a for a, b in zip(origin, through))
        if dz == 0:
            return None
        distance = (height - origin[2]) / dz
        if distance <= 0:
            return None
        return origin[0] + distance * dx, origin[1] + distance * dy
