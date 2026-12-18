"""ARX X5 kinematics on the public dual_x5 mount, without Isaac or downloaded assets."""

import math

import numpy as np
import pytest

pytest.importorskip("scipy")
from benchmarks.dojo.motion import Arm


@pytest.mark.parametrize(("side", "base_x"), [("left", -0.3), ("right", 0.3)])
def test_downward_approach_and_return(urdf, side, base_x):
    arm = Arm(urdf, side)
    start = np.zeros(6)
    jaw, rotation = arm.fk(start)
    np.testing.assert_allclose(jaw, [base_x + 0.0005, -0.2022, 0.9215], atol=1e-6)
    np.testing.assert_allclose(rotation[:, 0], [0, 1, 0], atol=1e-6)

    x = base_x / 2
    hover = arm.path(start, [x, -0.19, 0.91])
    descend = arm.path(hover[-1], [x, -0.19, 0.79], speed=0.15)
    assert len(descend) >= 20
    for q in descend:
        point, frame = arm.fk(q)
        np.testing.assert_allclose(point[:2], [x, -0.19], atol=0.0003)
        np.testing.assert_allclose(frame[:, 0], [0, 0, -1], atol=1e-4)
        assert abs(frame[0, 1]) > 0.999
    assert point[2] == pytest.approx(0.79, abs=1e-5)
    lift = arm.path(descend[-1], [x, -0.19, 0.91])
    home = arm.home(lift[-1])
    path = np.vstack([start, hover, descend, lift, home])
    assert np.max(np.abs(np.diff(path, axis=0))) <= 5 / 25 + 1e-8
    np.testing.assert_allclose(path[-1], start, atol=1e-9)


def test_parallel_jaws_do_not_flip_during_base_pan(urdf):
    arm = Arm(urdf, "left")
    start = arm.path(np.zeros(6), [-0.35, -0.2, 0.86])[-1]
    target = [0.0, -0.18, 0.83]
    turn = 1.2
    path = arm.path(start, target, yaw=turn)
    assert np.max(np.abs(np.diff(np.vstack([start, path]), axis=0))) <= 5 / 25 + 1e-8
    point, frame = arm.fk(path[-1])
    np.testing.assert_allclose(point, target, atol=1e-5)
    assert abs(frame[:, 1] @ [math.cos(turn), math.sin(turn), 0]) > 0.999
    equivalent = arm.path(path[-1], target, yaw=turn + math.pi)
    assert np.max(np.abs(equivalent - path[-1])) < 1e-4


def test_invalid_x5_moves(urdf):
    arm = Arm(urdf, "right")
    target = [0.25, -0.23, 0.88]
    with pytest.raises(ValueError, match="limits"):
        arm.path([0, 0, 0, 0, 0, math.pi], target)
    with pytest.raises(ValueError, match="Unreachable"):
        arm.path(np.zeros(6), [0.3, 0.15, 0.89])
    with pytest.raises(ValueError, match="finite"):
        arm.path(np.zeros(6), [0.3, math.nan, 0.89])
    with pytest.raises(ValueError, match="speed"):
        arm.path(np.zeros(6), target, speed=0)
    with pytest.raises(ValueError, match="left or right"):
        Arm(urdf, "bad")
