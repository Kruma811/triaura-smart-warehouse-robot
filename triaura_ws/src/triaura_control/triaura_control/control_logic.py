"""Obstacle avoidance and speed limiting for TRIAURA. No ROS imports, so it can be unit tested.

Points are in base_footprint: origin on the floor midway between the drive wheels,
X forward, Y left. Units: metres, radians, seconds.
"""
import math
from dataclasses import dataclass


@dataclass
class Config:
    # Robot outline, from the CAD model
    lidar_x: float = 0.045
    front: float = 0.100          # drive axle to front edge
    rear: float = 0.180           # drive axle to rear edge
    swing_radius: float = 0.210   # circle swept by the rear corners when turning on the spot
    # Behaviour
    side_margin: float = 0.020
    max_linear: float = 0.20
    max_angular: float = 0.80
    turn_speed: float = 0.60
    stop_distance: float = 0.15   # gap in front of the robot at which it stops
    slow_distance: float = 0.50   # gap at which it starts to slow down
    resume_distance: float = 0.80  # gap needed ahead before a turn ends

    @property
    def half_corridor(self):
        """Wide enough that anything passed at the side cannot be hit by a later turn."""
        return self.swing_radius + self.side_margin

    def validate(self):
        if any(value < 0 for value in vars(self).values()):
            raise ValueError('control parameters must not be negative')
        if self.front + self.stop_distance <= self.swing_radius:
            raise ValueError('front + stop_distance must exceed swing_radius, '
                             'or the robot could not turn away after stopping')
        if not self.stop_distance < self.slow_distance <= self.resume_distance:
            raise ValueError('need stop_distance < slow_distance <= resume_distance')


def scan_to_points(ranges, angle_min, angle_increment, range_min, range_max, lidar_x):
    """Convert a laser scan to (x, y) points. No return (+inf) means nothing was seen."""
    points = []
    for i, r in enumerate(ranges):
        if r == -math.inf:
            r = range_min          # closer than the sensor can measure
        elif not math.isfinite(r) or r < range_min or r > range_max:
            continue
        a = angle_min + i * angle_increment
        points.append((lidar_x + r * math.cos(a), r * math.sin(a)))
    return points


def clearance(points, heading, edge, half_width):
    """Free distance beyond the robot's edge along a heading, for a corridor of given width."""
    c, s = math.cos(heading), math.sin(heading)
    best = math.inf
    for x, y in points:
        ahead = c * x + s * y
        if ahead > 0.0 and abs(c * y - s * x) < half_width:
            best = min(best, ahead - edge)
    return best


def turn_blocked(points, cfg):
    limit = cfg.swing_radius ** 2
    return any(x * x + y * y < limit for x, y in points)


def _scale(gap, cfg):
    return max(0.0, min(1.0, (gap - cfg.stop_distance) / (cfg.slow_distance - cfg.stop_distance)))


def limit_command(points, linear, angular, cfg):
    """Limit a requested velocity so that the robot does not drive or turn into an obstacle."""
    linear = max(-cfg.max_linear, min(cfg.max_linear, linear))
    angular = max(-cfg.max_angular, min(cfg.max_angular, angular))
    if linear > 0.0:
        linear *= _scale(clearance(points, 0.0, cfg.front, cfg.half_corridor), cfg)
    elif linear < 0.0:
        linear *= _scale(clearance(points, math.pi, cfg.rear, cfg.half_corridor), cfg)
    if turn_blocked(points, cfg):
        angular = 0.0
    return linear, angular


class Avoider:
    """Drive forward; when blocked, turn towards the nearest open direction."""

    STEP = math.radians(10)

    def __init__(self, cfg):
        self.cfg = cfg
        self.reset()

    def reset(self):
        self.state = 'DRIVE'
        self.turn_sign = 0
        self.turn_until = 0.0

    def _begin_turn(self, points):
        cfg = self.cfg
        options = []
        for k in range(1, 19):
            for sign in ((1,) if k == 18 else (1, -1)):
                gap = clearance(points, sign * k * self.STEP, cfg.front, cfg.half_corridor)
                options.append((min(gap, cfg.resume_distance), -k, sign))
        gap, _, self.turn_sign = max(options)
        # In a tight space no direction may reach resume_distance, so accept nearly the best one
        self.turn_until = max(cfg.stop_distance * 1.2, 0.9 * gap)

    def step(self, points):
        """Return (linear, angular) for the current scan points."""
        cfg = self.cfg
        gap = clearance(points, 0.0, cfg.front, cfg.half_corridor)
        if turn_blocked(points, cfg):
            # Something entered the turning circle: back away if the rear is free
            self.state = 'BACK_OFF'
            self.turn_sign = 0
            return limit_command(points, -0.5 * cfg.max_linear, 0.0, cfg)
        if self.state == 'TURN':
            if gap >= self.turn_until:
                self.state = 'DRIVE'
        elif gap <= cfg.stop_distance * 1.1:
            self.state = 'TURN'
            self._begin_turn(points)
        else:
            self.state = 'DRIVE'
        if self.state == 'TURN':
            return 0.0, self.turn_sign * cfg.turn_speed
        linear, _ = limit_command(points, cfg.max_linear, 0.0, cfg)
        # Creep instead of approaching the stop distance ever more slowly
        return max(linear, 0.02), 0.0
