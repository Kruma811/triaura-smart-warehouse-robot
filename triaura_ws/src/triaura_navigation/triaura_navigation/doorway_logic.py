"""Doorway detection from a 2D laser scan, and the steps to drive through it. No ROS imports.

A doorway is an opening of suitable width in a straight wall: wall on both sides,
and laser beams passing through the middle. Units: metres, radians, seconds.
"""
import math
from dataclasses import dataclass

import numpy as np

from triaura_control.control_logic import Avoider, clearance, turn_blocked


@dataclass
class DoorConfig:
    min_width: float = 0.60
    max_width: float = 1.10
    line_tolerance: float = 0.03   # how far a wall point may lie from the wall line
    min_wall: float = 0.20         # length of wall that must be visible on each side
    open_depth: float = 0.40       # beams must reach at least this far past the opening
    standoff: float = 0.65         # distance in front of the door at which the robot lines up
    exit_distance: float = 0.50    # distance past the door at which crossing is complete
    speed: float = 0.20
    turn_speed: float = 0.60
    confirmations: int = 3         # matching scans needed before a door is trusted
    approach_timeout: float = 90.0
    cross_timeout: float = 45.0


@dataclass
class Door:
    x: float       # centre of the opening
    y: float
    yaw: float     # direction of travel through the opening
    width: float


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def find_doors(ranges, angle_min, angle_increment, range_min, range_max, cfg):
    """Return the doors seen in one scan, in the laser frame, nearest first."""
    r = np.asarray(ranges, dtype=float)
    angles = angle_min + np.arange(len(r)) * angle_increment
    hit = np.isfinite(r) & (r >= range_min) & (r <= range_max)
    nothing = np.isposinf(r)
    cos, sin = np.cos(angles), np.sin(angles)
    points = np.stack([r[hit] * cos[hit], r[hit] * sin[hit]], axis=1)

    doors = []
    for centre, along in _find_lines(points, cfg):
        normal = np.array([-along[1], along[0]])
        offset = float(centre @ normal)
        if abs(offset) < 0.15:
            continue                       # the sensor is in line with this wall
        near = np.abs(points @ normal - offset) < cfg.line_tolerance
        t = np.sort(points[near] @ along)
        for a, b in zip(t[:-1], t[1:]):
            if not cfg.min_width <= b - a <= cfg.max_width:
                continue
            left, right = t[(t <= a) & (t >= a - 0.5)], t[(t >= b) & (t <= b + 0.5)]
            if min(np.ptp(left), np.ptp(right)) < cfg.min_wall or min(len(left), len(right)) < 4:
                continue
            # Beams crossing the middle of the opening must continue past the wall line
            facing = cos * normal[0] + sin * normal[1]
            with np.errstate(divide='ignore', invalid='ignore'):
                reach = offset / facing
            valid = (np.abs(facing) > 1e-6) & (reach > 0)
            cross = np.where(valid, reach * (cos * along[0] + sin * along[1]), np.inf)
            margin = 0.1 * (b - a)
            inside = valid & (cross > a + margin) & (cross < b - margin) & (hit | nothing)
            passed = nothing | (r > reach + cfg.open_depth)
            if inside.sum() < 3 or passed[inside].mean() < 0.85:
                continue
            middle = normal * offset + along * (a + b) / 2
            ahead = normal * math.copysign(1.0, offset)
            doors.append(Door(float(middle[0]), float(middle[1]),
                              math.atan2(ahead[1], ahead[0]), float(b - a)))
    return sorted(doors, key=lambda d: math.hypot(d.x, d.y))


def _find_lines(points, cfg, max_lines=8, min_points=12):
    """Find straight walls: repeatedly take the line with the most points on it."""
    lines = []
    rest = points
    while len(lines) < max_lines and len(rest) >= min_points:
        starts, steps = [], []
        for k in (4, 10):
            step = np.roll(rest, -k, axis=0) - rest
            length = np.hypot(step[:, 0], step[:, 1])
            good = (length > 0.08) & (length < 1.0)
            starts.append(rest[good])
            steps.append(step[good] / length[good, None])
        start, step = np.concatenate(starts), np.concatenate(steps)
        if len(start) == 0:
            break
        normals = np.stack([-step[:, 1], step[:, 0]], axis=1)
        distance = np.abs(normals @ rest.T - np.sum(normals * start, axis=1)[:, None])
        on_line = distance < cfg.line_tolerance
        best = on_line[np.argmax(on_line.sum(axis=1))]
        if best.sum() < min_points:
            break
        chosen = rest[best]
        centre = chosen.mean(axis=0)
        _, _, axes = np.linalg.svd(chosen - centre, full_matrices=False)
        lines.append((centre, axes[0]))
        rest = rest[~best]
    return lines


def to_world(door, pose, lidar_x):
    """Move a door from the laser frame to the frame of pose (x, y, yaw)."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return Door(x + c * (door.x + lidar_x) - s * door.y,
                y + s * (door.x + lidar_x) + c * door.y,
                wrap(door.yaw + yaw), door.width)


class DoorwayCrosser:
    """SEARCH -> APPROACH -> ALIGN -> CROSS -> DONE."""

    def __init__(self, cfg, robot):
        self.cfg = cfg
        self.robot = robot             # control_logic.Config: robot outline and clearances
        self.reset()

    def reset(self):
        self.state = 'SEARCH'
        self.door = None
        self.seen = 0
        self.since = None
        self.ignore_until = -math.inf
        self.side = 1
        self.avoider = Avoider(self.robot)

    def _enter(self, state, now):
        self.state = state
        self.since = now

    def _give_up(self, now):
        """Forget this door and move elsewhere before trying again."""
        self.reset()
        self.ignore_until = now + 8.0

    def observe(self, doors, pose, now):
        """Use the doors (world frame) from one scan, taken at this robot pose."""
        if self.state in ('CROSS', 'DONE') or now < self.ignore_until:
            return
        if self.door is None:
            if doors:
                self.door, self.seen = doors[0], 1
            return
        match = [d for d in doors if math.hypot(d.x - self.door.x, d.y - self.door.y) < 0.35
                 and abs(math.sin(d.yaw - self.door.yaw)) < 0.35]
        if not match:
            if self.state == 'SEARCH':
                self.seen -= 1
                if self.seen <= 0:
                    self.door = None
            return
        new = min(match, key=lambda d: math.hypot(d.x - self.door.x, d.y - self.door.y))
        if math.cos(new.yaw - self.door.yaw) < 0:
            new = Door(new.x, new.y, wrap(new.yaw + math.pi), new.width)
        self.seen += 1
        k = max(0.2, 1.0 / self.seen)
        old = self.door
        self.door = Door(old.x + k * (new.x - old.x), old.y + k * (new.y - old.y),
                         wrap(old.yaw + k * wrap(new.yaw - old.yaw)),
                         old.width + k * (new.width - old.width))

    def _door_coordinates(self, pose):
        """Distance past the door, and distance to the left of its centre line."""
        dx, dy = pose[0] - self.door.x, pose[1] - self.door.y
        c, s = math.cos(self.door.yaw), math.sin(self.door.yaw)
        return c * dx + s * dy, -s * dx + c * dy

    def _drive(self, error):
        turn = max(-self.cfg.turn_speed, min(self.cfg.turn_speed, 1.5 * error))
        return (self.cfg.speed * math.cos(error) if abs(error) < 0.5 else 0.0), turn

    def _free_heading(self, points, bearing, distance):
        """The open direction closest to the bearing, or None."""
        need = min(distance, 0.60)
        for k in range(13):
            for sign in ((self.side,) if k == 0 else (self.side, -self.side)):
                heading = wrap(bearing + sign * k * math.radians(10))
                if clearance(points, heading, self.robot.front, self.robot.half_corridor) >= need:
                    if k:
                        self.side = sign
                    return heading
        return None

    def step(self, points, pose, now):
        """Return the requested (linear, angular) velocity. Points are in the robot frame."""
        cfg = self.cfg
        if self.state == 'DONE':
            return 0.0, 0.0
        if self.state == 'SEARCH':
            if self.door is not None and self.seen >= cfg.confirmations:
                self._enter('APPROACH', now)
            else:
                return self.avoider.step(points)
        past, left = self._door_coordinates(pose)

        if self.state == 'CROSS':
            if past >= cfg.exit_distance:
                self._enter('DONE', now)
                return 0.0, 0.0
            if now - self.since > cfg.cross_timeout:
                self._give_up(now)
                return 0.0, 0.0
            return self._drive(wrap(self.door.yaw - math.atan(2.0 * left) - pose[2]))

        if now - self.since > cfg.approach_timeout:
            self._give_up(now)
            return 0.0, 0.0
        if turn_blocked(points, self.robot):
            return -0.5 * cfg.speed, 0.0   # too close to turn, so back away first

        if self.state == 'APPROACH':
            goal_x = self.door.x - cfg.standoff * math.cos(self.door.yaw)
            goal_y = self.door.y - cfg.standoff * math.sin(self.door.yaw)
            dx, dy = goal_x - pose[0], goal_y - pose[1]
            distance = math.hypot(dx, dy)
            lined_up = abs(left) < 0.08 and -1.2 < past < -0.4
            if distance > 0.08 and not lined_up:
                heading = self._free_heading(points, wrap(math.atan2(dy, dx) - pose[2]), distance)
                if heading is None:
                    return 0.0, self.side * cfg.turn_speed
                linear, angular = self._drive(heading)
                return min(linear, max(0.05, distance)), angular
            self._enter('ALIGN', now)

        error = wrap(self.door.yaw - pose[2])
        if abs(error) > 0.05:
            return 0.0, math.copysign(max(0.15, min(cfg.turn_speed, 1.5 * abs(error))), error)
        self._enter('CROSS', now)
        return 0.0, 0.0
