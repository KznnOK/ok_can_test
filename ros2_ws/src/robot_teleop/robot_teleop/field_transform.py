"""フィールド座標系（操縦者視点）の速度を機体座標系へ変換する純粋関数。

座標系（REP-103）：
  x = 前、y = 左、yaw = 上から見て反時計回り（CCW）が正。
"""

import math


def field_to_body_velocity(vx_field: float, vy_field: float, yaw_rad: float) -> tuple[float, float]:
    """操縦者視点の速度 (vx_field, vy_field) を、機体姿勢 yaw_rad を使って機体座標へ回転する。

    機体が +yaw_rad 回転しているとき、フィールド速度を機体座標へ移すには -yaw_rad 回転する：
      vx_body =  vx_field * cos(yaw) + vy_field * sin(yaw)
      vy_body = -vx_field * sin(yaw) + vy_field * cos(yaw)
    """
    c = math.cos(yaw_rad)
    s = math.sin(yaw_rad)
    vx_body = vx_field * c + vy_field * s
    vy_body = -vx_field * s + vy_field * c
    return vx_body, vy_body
