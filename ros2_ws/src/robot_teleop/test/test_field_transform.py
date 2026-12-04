"""フィールド座標系 → 機体座標系変換の単体テスト。"""

import math
import pytest
from robot_teleop.field_transform import field_to_body_velocity


def test_yaw_zero_unchanged():
    vx, vy = field_to_body_velocity(0.5, 0.2, 0.0)
    assert vx == pytest.approx(0.5)
    assert vy == pytest.approx(0.2)


def test_yaw_90deg_ccw_forward_becomes_body_right():
    # 機体が左（+90°）を向いているときに操縦者視点で前進 (+vx) -> 機体から見ると右 (-vy)
    vx, vy = field_to_body_velocity(0.5, 0.0, math.pi / 2.0)
    assert vx == pytest.approx(0.0, abs=1e-9)
    assert vy == pytest.approx(-0.5, abs=1e-9)


def test_yaw_180deg_forward_becomes_body_backward():
    # 機体が後ろ（180°）を向いているときに操縦者視点で前進 (+vx) -> 機体から見ると後退 (-vx)
    vx, vy = field_to_body_velocity(0.5, 0.0, math.pi)
    assert vx == pytest.approx(-0.5, abs=1e-9)
    assert vy == pytest.approx(0.0, abs=1e-9)


def test_yaw_minus90deg_left_becomes_body_backward():
    # 機体が右（-90°）を向いているときに操縦者視点で左移動 (+vy) -> 機体から見ると後退 (-vx)
    vx, vy = field_to_body_velocity(0.0, 0.5, -math.pi / 2.0)
    assert vx == pytest.approx(-0.5, abs=1e-9)
    assert vy == pytest.approx(0.0, abs=1e-9)
