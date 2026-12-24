"""Pure-Python obstacle avoidance logic (no ROS dependency, so it is easy to unit test)."""
from dataclasses import dataclass
from math import isfinite, pi
from typing import Sequence, Tuple


@dataclass(frozen=True)
class AvoidParams:
    stop_distance: float = 0.5      # metres: closer than this in front -> must turn
    slow_distance: float = 1.0      # metres: closer than this -> slow down
    max_linear: float = 0.3         # m/s
    max_angular: float = 1.0        # rad/s
    front_half_angle: float = pi / 6  # +/- 30 degrees counts as "front"


def _sector_min(ranges: Sequence[float], angle_min: float, angle_inc: float,
                lo: float, hi: float) -> float:
    """Smallest valid range reading between angles lo and hi (radians)."""
    best = float("inf")
    for i, r in enumerate(ranges):
        if not isfinite(r) or r <= 0.0:
            continue
        angle = angle_min + i * angle_inc
        if lo <= angle <= hi and r < best:
            best = r
    return best


def compute_command(ranges: Sequence[float], angle_min: float, angle_inc: float,
                    params: AvoidParams = AvoidParams()) -> Tuple[float, float]:
    """Return (linear_velocity, angular_velocity) for a LaserScan-like input.

    - Path clear: drive forward at full speed.
    - Obstacle inside slow_distance: slow down proportionally.
    - Obstacle inside stop_distance: stop and rotate towards the freer side.
    """
    fa = params.front_half_angle
    front = _sector_min(ranges, angle_min, angle_inc, -fa, fa)
    if front >= params.slow_distance:
        return params.max_linear, 0.0

    if front > params.stop_distance:
        scale = (front - params.stop_distance) / (params.slow_distance - params.stop_distance)
        return params.max_linear * scale, 0.0

    eps = 1e-6  # keep the side sectors from overlapping the front sector's edge readings
    left = _sector_min(ranges, angle_min, angle_inc, fa + eps, pi / 2 + eps)
    right = _sector_min(ranges, angle_min, angle_inc, -pi / 2 - eps, -fa - eps)
    # Turn towards the side with more free space (positive angular = counter-clockwise = left).
    direction = 1.0 if left >= right else -1.0
    return 0.0, direction * params.max_angular
