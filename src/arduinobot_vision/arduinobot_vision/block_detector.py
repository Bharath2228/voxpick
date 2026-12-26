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

    def find_contours(self, hsv, lower, upper):
        mask = cv2.inRange(hsv, lower, upper)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        return [contour for contour in contours
                if self.min_contour_area <= cv2.contourArea(contour) <= self.max_contour_area]

    def find_centroids(self, hsv, lower, upper):
        centroids = []
        for contour in self.find_contours(hsv, lower, upper):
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

    def detect_contours(self, hsv):
        return {
            'red': [contour for limits in self.red_ranges
                    for contour in self.find_contours(hsv, *limits)],
            'blue': self.find_contours(hsv, *self.blue_range),
            'green': self.find_contours(hsv, *self.green_range),
            'yellow': self.find_contours(hsv, *self.yellow_range),
        }

    @staticmethod
    def measure_top(contour, depth, k, rotation, camera_position):
        """
        Find the middle and height (x, y, z) of a block's top face, or None without depth.

        depth is in meters along the camera's z axis. rotation and camera_position turn
        camera coordinates into the robot's.
        """
        mask = np.zeros(depth.shape, dtype=np.uint8)
        cv2.drawContours(mask, [contour], -1, 255, cv2.FILLED)
        v, u = np.nonzero(mask)
        z = depth[v, u]
        good = np.isfinite(z) & (z > 0)
        if not good.any():
            return None
        u, v, z = u[good], v[good], z[good]
        x_ray, y_ray, _ = BlockDetector.pixel_to_ray(u, v, k)
        points = np.stack([x_ray * z, y_ray * z, z], axis=1) @ np.asarray(rotation).T
        points += np.asarray(camera_position)

        # The outline also covers the sides of the block, which lie below the top. The
        # highest points alone would read too high when the depth is noisy, so take the
        # median of everything near them.
        heights = points[:, 2]
        near_top = heights > np.percentile(heights, 90) - 0.03
        x, y, _ = points[near_top].mean(axis=0)
        return float(x), float(y), float(np.median(heights[near_top]))

    @staticmethod
    def pixel_to_ray(u, v, k):
        """Direction in which the camera sees pixel (u, v); k is the matrix from CameraInfo."""
        # Pixel 0 covers 0 to 1 in the camera's coordinates, so its middle is at 0.5
        return (u + 0.5 - k[2]) / k[0], (v + 0.5 - k[5]) / k[4], 1.0

    @staticmethod
    def uncovered(blocks):
        """
        Leave out the blocks that lie under another one.

        Only a side of such a block is visible, so its position is wrong, and it can't be
        picked before the block on top. blocks holds (color, (x, y, z of the top)).
        """
        def covers(upper, lower):
            return (upper[2] - lower[2] > 0.03
                    and np.hypot(upper[0] - lower[0], upper[1] - lower[1]) < 0.08)

        return [(color, top) for color, top in blocks
                if not any(covers(other, top) for _, other in blocks)]
