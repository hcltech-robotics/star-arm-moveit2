import importlib.util
from pathlib import Path

import pytest

spec = importlib.util.spec_from_file_location(
    'teleop', Path(__file__).parent.parent / 'scripts' / 'teleop.py')
teleop = importlib.util.module_from_spec(spec)
spec.loader.exec_module(teleop)


def test_step_is_limited_per_joint():
    # Far target: each joint moves at most one step, in its own direction.
    assert teleop.step_toward([0.0, 0.0, 1.0], [1.0, -0.005, 1.0], 0.01) == [0.01, -0.005, 1.0]


def test_gripper_maps_and_clamps():
    m = lambda x: teleop.map_gripper(x, 0.0, -0.02, 0.0, -0.03)  # noqa: E731
    assert m(-0.01) == pytest.approx(-0.015)   # half closed
    assert m(0.005) == 0.0                     # past open
    assert m(-0.05) == pytest.approx(-0.03)    # past closed


def test_blocked_grip_is_held_until_released():
    # Cello: closed is negative. Last goal -0.020, fingers stopped on an object at -0.010.
    h = lambda goal, measured: teleop.hold_grip(goal, -0.020, measured, -1.0, 0.0015)  # noqa: E731
    assert h(-0.025, -0.010)        # squeezing further: hold
    assert h(-0.015, -0.010)        # trigger eased but still past the object: hold
    assert not h(-0.005, -0.010)    # opened past the fingers: send
    assert not h(-0.025, -0.0195)   # fingers reached the goal (free closing): send
    # Fingers still moving toward the goal also hold briefly; they send once within margin.
    assert not h(-0.025, -0.019)


def test_wrist_past_half_turn_is_flagged():
    # Seen on the real Violin: joint6 read -270.9 deg after the handle was turned.
    joints = ['joint4', 'joint6']
    assert teleop.past_half_turn(joints, [3.11, -4.728]) == ['joint6']
    assert teleop.past_half_turn(joints, [3.11, -3.1]) == []
