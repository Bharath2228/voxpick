"""The products the detector learns, and how they rest on the table."""
import math

import numpy as np

# In the order of their class numbers: width, depth and height in meters
PRODUCTS = {
    'coffee_can': (0.103, 0.103, 0.141),
    'coffee_jar': (0.097, 0.079, 0.186),
    'chocolate_powder': (0.062, 0.107, 0.144),
    'tea_box': (0.150, 0.100, 0.148),
}

MAX_HEIGHT_ERROR = 0.02  # m, between the measured height and the product's size
MAX_COVERED = 0.05       # share of the top that something else may cover


def resting_pose(product, x, y, table_top, yaw, side=None):
    """
    Return the position and the quaternion (x, y, z, w) of a product on the table.

    x, y is where the middle of the product goes. It stands if side is None. Otherwise it lies
    down, turned around its own axis by side (radians).
    """
    width, depth, height = PRODUCTS[product]
    turn = math.cos(yaw / 2), math.sin(yaw / 2)
    if side is None:
        return (x, y, table_top), (0.0, 0.0, turn[1], turn[0])

    # Turned by side, tipped over by 90 degrees, then turned by yaw. The model's origin is in
    # the middle of its bottom, which now faces sideways.
    half = math.sqrt(0.5)
    spin = math.cos(side / 2), math.sin(side / 2)
    quaternion = (
        half * (turn[0] * spin[0] + turn[1] * spin[1]),
        half * (turn[1] * spin[0] - turn[0] * spin[1]),
        half * (turn[0] * spin[1] + turn[1] * spin[0]),
        half * (turn[0] * spin[0] - turn[1] * spin[1]),
    )
    if product == 'coffee_can':
        above_table = width / 2
    else:
        above_table = (width * abs(math.sin(side)) + depth * abs(math.cos(side))) / 2
    position = (x - math.sin(yaw) * height / 2, y + math.cos(yaw) * height / 2,
                table_top + above_table)
    return position, quaternion


def top_corners(product, x, y, table_top, yaw, side=None):
    """Return the four corners (x, y, z) of a product's top, in order around it."""
    width, depth, height = PRODUCTS[product]
    if side is None:
        across, along, up = width, depth, height
        if product == 'coffee_can':
            yaw = 0.0  # it is round, so turning it changes nothing
    elif product == 'coffee_can':
        across, along, up = width, height, width
    else:
        across = width * abs(math.cos(side)) + depth * abs(math.sin(side))
        along = height
        up = width * abs(math.sin(side)) + depth * abs(math.cos(side))
    corners = []
    for right, forward in ((-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)):
        right, forward = right * across, forward * along
        corners.append((x + right * math.cos(yaw) - forward * math.sin(yaw),
                        y + right * math.sin(yaw) + forward * math.cos(yaw), table_top + up))
    return corners


def footprint_radius(product, lying):
    """Return how far a product can reach from its middle on the table."""
    width, depth, height = PRODUCTS[product]
    if product == 'coffee_can' and not lying:
        return width / 2
    return math.hypot(max(width, depth), height if lying else min(width, depth)) / 2


def measure_product(product, corners, depth, k, rotation, camera_position, table_top):
    """
    Return the middle of a product's top in base_link and the angle to close the fingers at.

    corners are the four pixels around its top. Returns None if the arm covers part of the
    top, or if the height doesn't fit the product.
    """
    corners = np.asarray(corners, dtype=float)
    fx, fy, cx, cy = k[0], k[4], k[2], k[5]

    def heights(share):
        """Heights measured in the middle part of the top."""
        steps = np.linspace(-share / 2, share / 2, 9)
        side, other = corners[1] - corners[0], corners[3] - corners[0]
        pixels = np.array([corners.mean(axis=0) + a * side + b * other
                           for a in steps for b in steps]).round().astype(int)
        u = pixels[:, 0].clip(0, depth.shape[1] - 1)
        v = pixels[:, 1].clip(0, depth.shape[0] - 1)
        z = depth[v, u]
        points = np.stack([(u - cx) / fx * z, (v - cy) / fy * z, z], axis=1)
        found = (points @ rotation.T + camera_position)[:, 2]
        return found[np.isfinite(found)]

    middle = heights(0.3)
    if len(middle) < 40:
        return None
    top = float(np.median(middle))
    if min(abs(top - table_top - size) for size in PRODUCTS[product]) > MAX_HEIGHT_ERROR:
        return None
    if np.mean(heights(0.9) > top + MAX_HEIGHT_ERROR) > MAX_COVERED:
        return None

    points = []
    for u, v in corners:
        ray = rotation @ np.array([(u - cx) / fx, (v - cy) / fy, 1.0])
        points.append(camera_position + ray * (top - camera_position[2]) / ray[2])
    points = np.array(points)
    # The fingers close along the shorter side
    sides = points[1] - points[0], points[2] - points[1]
    x, y, _ = min(sides, key=np.linalg.norm)
    return (*points.mean(axis=0)[:2].tolist(), top), math.atan2(y, x)
