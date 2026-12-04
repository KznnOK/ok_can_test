"""/joy と /imu/yaw を受けて /cmd_vel（機体座標）を出す。

操縦者視点（field_centric=True）のときは、スティック入力 (vx_field, vy_field) を
IMU のヨー角 (/imu/yaw) で機体座標へ回転してから /cmd_vel に流す。
"""

import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, Float32

from robot_teleop.field_transform import field_to_body_velocity


class TeleopNode(Node):

    def __init__(self):
        super().__init__('teleop_node')
        int_params = ['axis_linear_x', 'axis_linear_y', 'axis_angular_z', 'button_slow']
        double_params = ['sign_linear_x', 'sign_linear_y', 'sign_angular_z',
                         'scale_linear', 'scale_angular', 'slow_factor']
        for name in int_params:
            self.declare_parameter(name, rclpy.Parameter.Type.INTEGER)
        for name in double_params:
            self.declare_parameter(name, rclpy.Parameter.Type.DOUBLE)
        self.declare_parameter('field_centric', True)
        self.declare_parameter('imu_timeout_sec', 1.0)

        self.p = {name: self.get_parameter(name).value
                  for name in int_params + double_params}
        self.field_centric = bool(self.get_parameter('field_centric').value)
        self.imu_timeout_sec = float(self.get_parameter('imu_timeout_sec').value)

        self.yaw_rad = 0.0
        self.last_imu_time = None

        self.get_logger().info(
            f'params: {self.p}, field_centric={self.field_centric}, '
            f'imu_timeout_sec={self.imu_timeout_sec}')

        self.create_subscription(Joy, '/joy', self.on_joy, 10)
        self.create_subscription(Float32, '/imu/yaw', self.on_imu_yaw, 10)
        self.create_subscription(Bool, '/teleop/field_centric', self.on_mode, 10)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def on_imu_yaw(self, msg: Float32):
        self.yaw_rad = float(msg.data)
        self.last_imu_time = time.monotonic()

    def on_mode(self, msg: Bool):
        new_mode = bool(msg.data)
        if new_mode != self.field_centric:
            self.field_centric = new_mode
            label = '操縦者視点 (Field-Centric)' if self.field_centric else '機体視点 (Body-Centric)'
            self.get_logger().info(f'操縦モード切替: {label}')

    def on_joy(self, msg):
        p = self.p
        try:
            factor = p['slow_factor'] if msg.buttons[p['button_slow']] else 1.0
            vx_in = (msg.axes[p['axis_linear_x']] * p['sign_linear_x']
                     * p['scale_linear'] * factor)
            vy_in = (msg.axes[p['axis_linear_y']] * p['sign_linear_y']
                     * p['scale_linear'] * factor)
            wz_in = (msg.axes[p['axis_angular_z']] * p['sign_angular_z']
                     * p['scale_angular'] * factor)

            if self.field_centric:
                now = time.monotonic()
                if self.last_imu_time is None or (now - self.last_imu_time) > self.imu_timeout_sec:
                    self.get_logger().warning(
                        '/imu/yaw が未受信または途絶中です（yaw=0 として機体視点で動作）',
                        throttle_duration_sec=3.0)
                    vx_body, vy_body = vx_in, vy_in
                else:
                    vx_body, vy_body = field_to_body_velocity(vx_in, vy_in, self.yaw_rad)
            else:
                vx_body, vy_body = vx_in, vy_in

            t = Twist()
            t.linear.x = vx_body
            t.linear.y = vy_body
            t.angular.z = wz_in
            self.pub.publish(t)
        except IndexError:
            self.get_logger().error(
                f'/joy に指定の番号の軸・ボタンがありません'
                f'（axes {len(msg.axes)} 個, buttons {len(msg.buttons)} 個）。'
                f'params.yaml の番号を確認してください',
                throttle_duration_sec=1.0)
        except Exception as e:
            self.get_logger().error(f'/cmd_vel を作れません: {e}', throttle_duration_sec=1.0)


def main(args=None):
    rclpy.init(args=args)
    node = TeleopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
