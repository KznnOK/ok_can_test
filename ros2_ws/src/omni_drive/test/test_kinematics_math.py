"""kinematics_math の単体テスト（仕様書 §5.3 の符号の表）。"""

import math

import pytest

from omni_drive.kinematics_math import inverse_kinematics

ANGLES = [45.0, -45.0, 135.0, -135.0]  # FL, FR, RL, RR
L = 0.25
R = 0.05


def signs(values):
    return [int(math.copysign(1, v)) for v in values]


def test_forward():
    # 前進：FL −, FR +, RL −, RR +
    w = inverse_kinematics(0.5, 0.0, 0.0, ANGLES, L, R)
    assert signs(w) == [-1, 1, -1, 1]


def test_left():
    # 左へ平行移動：FL +, FR +, RL −, RR −
    w = inverse_kinematics(0.0, 0.5, 0.0, ANGLES, L, R)
    assert signs(w) == [1, 1, -1, -1]


def test_ccw():
    # 左旋回（反時計）：すべて +
    w = inverse_kinematics(0.0, 0.0, 1.0, ANGLES, L, R)
    assert signs(w) == [1, 1, 1, 1]
    assert w == pytest.approx([L / R] * 4)


def test_forward_value_matches_spec_example():
    # 仕様書 §10.3：前に 0.5 m/s、r = 0.05 m → [−7.07, +7.07, −7.07, +7.07]
    w = inverse_kinematics(0.5, 0.0, 0.0, ANGLES, L, R)
    assert w == pytest.approx([-7.0711, 7.0711, -7.0711, 7.0711], abs=1e-3)


def test_stop():
    w = inverse_kinematics(0.0, 0.0, 0.0, ANGLES, L, R)
    assert w == pytest.approx([0.0] * 4)
