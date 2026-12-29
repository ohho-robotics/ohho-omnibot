"""Play one joint trajectory as a stream of positions. No ROS imports.

``moveit_arm_gate`` wraps this. It turns a MoveIt trajectory into the same kind
of joint command that every other arm method sends, so MoveIt passes through
``arm_cmd_mux`` and the arm driver's limits instead of around them.
"""

import math


class TrajectoryError(ValueError):
    """The trajectory cannot be played safely."""


def _finite(values):
    return all(math.isfinite(value) for value in values)


class TrajectoryPlayer:
    """Samples positions between trajectory points.

    ``points`` is a list of ``(seconds, positions, velocities)``. Velocities may
    be empty, and then the motion between two points is linear.
    """

    def __init__(self, names, points):
        self.names = list(names)
        if not self.names or len(set(self.names)) != len(self.names):
            raise TrajectoryError("joint names are missing or repeated")
        if not points:
            raise TrajectoryError("trajectory has no points")
        width = len(self.names)
        self._points = []
        previous = None
        for seconds, positions, velocities in points:
            seconds = float(seconds)
            positions = [float(value) for value in positions]
            velocities = [float(value) for value in velocities]
            if len(positions) != width or len(velocities) not in (0, width):
                raise TrajectoryError("a point does not match the joint names")
            if not _finite([seconds, *positions, *velocities]):
                raise TrajectoryError("a point is not a finite number")
            if seconds < 0.0 or (previous is not None and seconds <= previous):
                raise TrajectoryError("point times must increase")
            previous = seconds
            self._points.append((seconds, positions, velocities))

    @property
    def duration(self):
        return self._points[-1][0]

    @property
    def goal(self):
        return dict(zip(self.names, self._points[-1][1]))

    def start_error(self, measured):
        """Largest distance between the first point and the measured joints."""
        return self._largest_error(self._points[0][1], measured)

    def goal_error(self, measured):
        """Largest distance between the last point and the measured joints."""
        return self._largest_error(self._points[-1][1], measured)

    def _largest_error(self, positions, measured):
        return max(
            abs(value - measured[name]) for name, value in zip(self.names, positions)
        )

    def sample(self, seconds):
        """Joint positions at ``seconds``, held at both ends."""
        points = self._points
        if seconds <= points[0][0]:
            return dict(zip(self.names, points[0][1]))
        if seconds >= points[-1][0]:
            return self.goal
        index = next(i for i, point in enumerate(points) if point[0] > seconds)
        t0, p0, v0 = points[index - 1]
        t1, p1, v1 = points[index]
        span = t1 - t0
        u = (seconds - t0) / span
        if not v0 or not v1:
            return {n: a + (b - a) * u for n, a, b in zip(self.names, p0, p1)}
        # Cubic Hermite, which matches the velocities at both points.
        h00 = (1 + 2 * u) * (1 - u) ** 2
        h10 = u * (1 - u) ** 2
        h01 = u * u * (3 - 2 * u)
        h11 = u * u * (u - 1)
        return {
            name: h00 * a + h10 * span * va + h01 * b + h11 * span * vb
            for name, a, va, b, vb in zip(self.names, p0, v0, p1, v1)
        }


# How far past the measured fingers the command stays while they hold something.
# The measured angle itself would press with no force and drop it.
GRIP_SQUEEZE_RAD = 0.1


def keep_grip(told, measured):
    """Gripper target that goes on pressing as it was told to, but not harder."""
    press = max(-GRIP_SQUEEZE_RAD, min(GRIP_SQUEEZE_RAD, told - measured))
    return measured + press
