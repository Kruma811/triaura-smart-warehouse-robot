import math

import pytest

from triaura_control.control_logic import (Avoider, Config, clearance, limit_command,
                                           scan_to_points, turn_blocked)

CFG = Config()


def test_default_config_is_valid():
    CFG.validate()


def test_config_that_could_not_turn_after_stopping_is_rejected():
    with pytest.raises(ValueError):
        Config(stop_distance=0.05).validate()


def test_scan_conversion_and_invalid_ranges():
    points = scan_to_points([1.0, math.inf, math.nan, 0.05, -math.inf],
                            0.0, math.pi / 2, 0.15, 12.0, 0.045)
    assert len(points) == 2                       # 1.0 m, and "too close" at 0.15 m
    assert points[0] == pytest.approx((1.045, 0.0))
    assert points[1] == pytest.approx((0.195, 0.0))


def test_left_is_positive_y():
    (x, y), = scan_to_points([1.0], math.pi / 2, 0.1, 0.15, 12.0, 0.045)
    assert (x, y) == pytest.approx((0.045, 1.0))


def test_clearance_is_measured_from_the_front_edge():
    assert clearance([(0.6, 0.0)], 0.0, CFG.front, CFG.half_corridor) == pytest.approx(0.5)
    assert clearance([(0.6, 0.5)], 0.0, CFG.front, CFG.half_corridor) == math.inf


def test_manual_command_stops_in_front_of_a_wall():
    linear, _ = limit_command([(CFG.front + CFG.stop_distance - 0.01, 0.0)], 0.2, 0.0, CFG)
    assert linear == 0.0


def test_manual_command_is_free_in_the_open_and_capped():
    assert limit_command([], 5.0, -5.0, CFG) == (CFG.max_linear, -CFG.max_angular)


def test_reverse_checks_the_rear():
    assert limit_command([(-0.30, 0.0)], -0.2, 0.0, CFG)[0] == 0.0
    assert limit_command([(0.30, 0.0)], -0.2, 0.0, CFG)[0] == -CFG.max_linear


def test_turn_is_refused_inside_the_swing_circle():
    near = [(0.0, 0.19)]
    assert turn_blocked(near, CFG)
    assert limit_command(near, 0.0, 0.5, CFG)[1] == 0.0


def test_avoider_turns_towards_the_open_side():
    wall_ahead = [(0.25, y / 100) for y in range(-40, 41, 2)]
    wall_left = [(x / 100, 0.40) for x in range(-40, 30, 2)]
    avoider = Avoider(CFG)
    linear, angular = avoider.step(wall_ahead + wall_left)
    assert (avoider.state, linear) == ('TURN', 0.0)
    assert angular < 0.0


def test_avoider_drives_when_clear():
    assert Avoider(CFG).step([]) == (CFG.max_linear, 0.0)
