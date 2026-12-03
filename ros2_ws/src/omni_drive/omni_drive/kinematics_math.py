"""4輪オムニ（×配置）の逆運動学。ROS に依存しない計算だけを置く（仕様書 §5.3）。

座標系：x = 前、y = 左、回転は上から見て反時計回り（CCW）が正。
車輪の並び：[FL, FR, RL, RR]。
車輪の正転 = その車輪が機体を上から見て反時計回りに押す向き。
"""

import math


def inverse_kinematics(vx, vy, wz, wheel_angles_deg, wheel_base_l, wheel_radius):
    """機体速度から各車輪の車輪軸の角速度 [rad/s] を求める。

    ωᵢ = ( −sin θᵢ · vx + cos θᵢ · vy + L · ωz ) / r

    vx, vy: 機体の速度 [m/s]
    wz: 機体の角速度 [rad/s]
    wheel_angles_deg: 車輪 i の位置角 θᵢ [deg]（[FL, FR, RL, RR] の順）
    wheel_base_l: 中心〜車輪の距離 L [m]
    wheel_radius: 車輪半径 r [m]
    戻り値: [FL, FR, RL, RR] の角速度 [rad/s]
    """
    result = []
    for angle_deg in wheel_angles_deg:
        theta = math.radians(angle_deg)
        omega = (-math.sin(theta) * vx
                 + math.cos(theta) * vy
                 + wheel_base_l * wz) / wheel_radius
        result.append(omega)
    return result
