"""LiDAR-based PD wall following (right-hand rule).

The controller keeps a fixed distance to the right-hand wall. The error is
(desired distance - measured distance); the derivative term damps oscillation.
If the way ahead is blocked, the robot turns left on the spot.
"""
import math
from dataclasses import dataclass


def sector_min(ranges, angle_min, angle_increment, center_deg, width_deg, max_range=3.5):
    """Smallest valid range inside a sector centred at center_deg (0 = front, +90 = left)."""
    best = max_range
    half = math.radians(width_deg) / 2.0
    center = math.radians(center_deg)
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r <= 0.0:
            continue
        a = angle_min + i * angle_increment
        diff = math.atan2(math.sin(a - center), math.cos(a - center))
        if abs(diff) <= half:
            best = min(best, r)
    return best


@dataclass
class PDWallFollower:
    desired_dist: float = 0.35   # m to the right wall
    kp: float = 2.0
    kd: float = 0.6
    linear_speed: float = 0.15   # m/s
    front_stop: float = 0.35     # m: closer than this ahead -> turn
    max_turn: float = 1.2        # rad/s
    _prev_error: float = 0.0

    def compute(self, front, right, dt):
        """Return (linear, angular) velocity from front and right distances."""
        if front < self.front_stop:
            self._prev_error = 0.0
            return 0.0, self.max_turn * 0.8  # blocked: rotate left in place
        error = self.desired_dist - right  # >0: too close to the wall -> turn left
        derivative = (error - self._prev_error) / dt if dt > 0 else 0.0
        self._prev_error = error
        angular = self.kp * error + self.kd * derivative
        angular = max(-self.max_turn, min(self.max_turn, angular))
        # slow down while turning hard
        linear = self.linear_speed * (1.0 - min(abs(angular) / self.max_turn, 0.7))
        return linear, angular
