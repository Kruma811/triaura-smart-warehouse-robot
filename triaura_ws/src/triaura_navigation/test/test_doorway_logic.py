import math

import numpy as np
import pytest

from triaura_control.control_logic import Config
from triaura_navigation.doorway_logic import (Door, DoorConfig, DoorwayCrosser, find_doors,
                                              to_world)

CFG = DoorConfig()
ANGLES = np.radians(np.arange(-180, 180))


def scan(boxes, noise=0.01):
    """Ranges from the origin to axis-aligned boxes (x0, y0, x1, y1)."""
    boxes = np.array(boxes, dtype=float)
    d = np.stack([np.cos(ANGLES), np.sin(ANGLES)], axis=1)
    d[np.abs(d) < 1e-9] = 1e-9
    a, b = boxes[None, :, :2] / d[:, None], boxes[None, :, 2:] / d[:, None]
    near, far = np.minimum(a, b).max(axis=2), np.maximum(a, b).min(axis=2)
    r = np.where((far >= near) & (near > 0), near, np.inf).min(axis=1)
    return r + np.random.default_rng(1).normal(0, noise, len(r))


def doors(boxes):
    return find_doors(scan(boxes), ANGLES[0], math.radians(1), 0.15, 12.0, CFG)


def wall_with_gap(low, high):
    return [(1.5, -1.5, 1.6, low), (1.5, high, 1.6, 1.5)]


ROOM = [(-1.6, -1.6, -1.5, 1.6), (-1.6, -1.6, 4.1, -1.5), (-1.6, 1.5, 4.1, 1.6),
        (4.0, -1.6, 4.1, 1.6)]


def test_finds_the_doorway():
    found = doors(ROOM + wall_with_gap(0.2, 1.0))
    assert len(found) == 1
    door = found[0]
    assert (door.x, door.y) == pytest.approx((1.5, 0.6), abs=0.05)
    assert door.width == pytest.approx(0.8, abs=0.08)
    assert door.yaw == pytest.approx(0.0, abs=0.05)


def test_open_space_beyond_the_doorway_counts_as_open():
    assert len(doors(wall_with_gap(-0.4, 0.4))) == 1


def test_no_doorway_in_a_closed_room():
    assert doors(ROOM + [(1.5, -1.5, 1.6, 1.5)]) == []


def test_closed_door_is_not_a_doorway():
    assert doors(ROOM + wall_with_gap(0.2, 1.0) + [(1.53, 0.2, 1.57, 1.0)]) == []


@pytest.mark.parametrize('low, high', [(-0.2, 0.2), (-0.8, 0.8)])
def test_wrong_width_is_rejected(low, high):
    assert doors(ROOM + wall_with_gap(low, high)) == []


def test_shadow_behind_a_box_is_not_a_doorway():
    assert doors(ROOM + [(0.7, -0.2, 1.0, 0.2)]) == []


def test_gap_between_a_box_and_a_side_wall_is_not_a_doorway():
    assert doors(ROOM + [(-0.85, 0.75, -0.55, 1.05)]) == []


def test_to_world():
    door = to_world(Door(1.0, 0.0, 0.0, 0.8), (2.0, 3.0, math.pi / 2), 0.045)
    assert (door.x, door.y, door.yaw) == pytest.approx((2.0, 4.045, math.pi / 2))


def test_one_sighting_is_not_enough():
    crosser = DoorwayCrosser(CFG, Config())
    crosser.observe([Door(1.5, 0.0, 0.0, 0.8)], (0, 0, 0), 0.0)
    crosser.step([], (0, 0, 0), 0.0)
    assert crosser.state == 'SEARCH'


def test_crosses_a_known_door_and_stops():
    crosser = DoorwayCrosser(CFG, Config())
    for i in range(CFG.confirmations):
        crosser.observe([Door(1.5, 0.3, 0.0, 0.8)], (0, 0, 0), i * 0.2)
    x = y = yaw = 0.0
    states = []
    for k in range(600):
        linear, angular = crosser.step([], (x, y, yaw), k * 0.1)
        if not states or states[-1] != crosser.state:
            states.append(crosser.state)
        x += linear * math.cos(yaw) * 0.1
        y += linear * math.sin(yaw) * 0.1
        yaw += angular * 0.1
    assert states[-2:] == ['CROSS', 'DONE']
    assert x == pytest.approx(2.0, abs=0.05)
    assert y == pytest.approx(0.3, abs=0.05)


def test_blocked_crossing_is_abandoned():
    crosser = DoorwayCrosser(CFG, Config())
    crosser.door, crosser.seen = Door(1.5, 0.0, 0.0, 0.8), 5
    crosser._enter('CROSS', 0.0)
    crosser.step([], (0.9, 0.0, 0.0), CFG.cross_timeout + 1.0)
    assert crosser.state == 'SEARCH' and crosser.door is None
