"""The last few centimetres before the arm works. No ROS imports.

Nav2 stops within 0.15 m of its goal, which is too far off for grasping. This
drives slowly and straight to the exact spot, and stops when the lidar sees
something in the way.
"""

import math

MAX_SPEED = 0.10
MAX_TURN = 0.30
GAIN = 1.0
NEAR_M = 0.015
NEAR_RAD = 0.03
SETTLED_S = 0.6
# Half the robot (nav2_params.yaml footprint) plus some room.
HALF_LENGTH_M = 0.15
HALF_WIDTH_M = 0.14
CLEARANCE_M = 0.06


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def to_robot(here, x, y):
    """A map point as the robot at ``here`` (x, y, yaw) sees it."""
    dx, dy = x - here[0], y - here[1]
    c, s = math.cos(here[2]), math.sin(here[2])
    return c * dx + s * dy, -s * dx + c * dy


def to_map(here, x, y):
    c, s = math.cos(here[2]), math.sin(here[2])
    return here[0] + c * x - s * y, here[1] + s * x + c * y


def outline(surface, spacing=0.02):
    """Points along the edge of a surface from the plan, on the map."""
    half_x, half_y = surface["size_x"] / 2.0, surface["size_y"] / 2.0
    across = [i * spacing for i in range(int(half_y / spacing) + 1)]
    along = [i * spacing for i in range(int(half_x / spacing) + 1)]
    edge = [(sx * half_x, s * y) for sx in (-1, 1) for y in across for s in (-1, 1)]
    edge += [(s * x, sy * half_y) for sy in (-1, 1) for x in along for s in (-1, 1)]
    place = (surface["x"], surface["y"], surface["yaw"])
    return [to_map(place, x, y) for x, y in edge]


def twist(dx, dy, turn):
    """Velocity towards a point ``dx, dy`` away while turning by ``turn``."""
    distance = math.hypot(dx, dy)
    speed = min(MAX_SPEED, GAIN * distance)
    scale = speed / distance if distance > 1e-6 else 0.0
    return (
        dx * scale,
        dy * scale,
        max(-MAX_TURN, min(MAX_TURN, GAIN * turn)),
    )


def _in_body(x, y):
    return abs(x) < HALF_LENGTH_M and abs(y) < HALF_WIDTH_M


def in_the_way(points, vx, vy):
    """The first point (robot frame) the body would touch, or None.

    Moves the robot's outline CLEARANCE_M along its path, 1 cm at a time.
    """
    speed = math.hypot(vx, vy)
    if speed < 0.005:
        return None
    steps = round(CLEARANCE_M / 0.01)
    path = [
        (vx / speed * 0.01 * i, vy / speed * 0.01 * i) for i in range(1, steps + 1)
    ]
    for x, y in points:
        if _in_body(x, y):
            continue  # The robot's own arm or body.
        if any(_in_body(x - px, y - py) for px, py in path):
            return x, y
    return None


def side(x, y):
    """Where a point is, in words."""
    if abs(x) >= abs(y):
        return "in front" if x > 0 else "behind"
    return "on the left" if y > 0 else "on the right"


class Settled:
    """True once the error has stayed small for a moment."""

    def __init__(self):
        self._since = None

    def update(self, dx, dy, turn, now):
        if math.hypot(dx, dy) > NEAR_M or abs(turn) > NEAR_RAD:
            self._since = None
            return False
        if self._since is None:
            self._since = now
        return now - self._since >= SETTLED_S
