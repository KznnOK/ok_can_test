"""/joy を受けるたびに /cmd_vel を出す（仕様書 §5.2）。

左スティック上下 → linear.x、左スティック左右 → linear.y、右スティック左右 → angular.z。
スティックの値（−1〜1）× スケール × 符号。slow ボタン（R1）を押している間は slow_factor 倍。
"""

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Joy


class TeleopNode(Node):

    def __init__(self):
        super().__init__('teleop_node')
        # 値はすべて params.yaml から読む（ここには既定値を書かない）
        int_params = ['axis_linear_x', 'axis_linear_y', 'axis_angular_z', 'button_slow']
        double_params = ['sign_linear_x', 'sign_linear_y', 'sign_angular_z',
                         'scale_linear', 'scale_angular', 'slow_factor']
        for name in int_params:
            self.declare_parameter(name, rclpy.Parameter.Type.INTEGER)
        for name in double_params:
            self.declare_parameter(name, rclpy.Parameter.Type.DOUBLE)
        self.p = {name: self.get_parameter(name).value
                  for name in int_params + double_params}
        self.get_logger().info(f'params: {self.p}')

        self.create_subscription(Joy, '/joy', self.on_joy, 10)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def on_joy(self, msg):
        p = self.p
        try:
            factor = p['slow_factor'] if msg.buttons[p['button_slow']] else 1.0
            t = Twist()
            t.linear.x = (msg.axes[p['axis_linear_x']] * p['sign_linear_x']
                          * p['scale_linear'] * factor)
            t.linear.y = (msg.axes[p['axis_linear_y']] * p['sign_linear_y']
                          * p['scale_linear'] * factor)
            t.angular.z = (msg.axes[p['axis_angular_z']] * p['sign_angular_z']
                           * p['scale_angular'] * factor)
            self.pub.publish(t)
        except IndexError:
            self.get_logger().error(
                f'/joy に指定の番号の軸・ボタンがありません'
                f'（axes {len(msg.axes)} 個, buttons {len(msg.buttons)} 個）。'
                f'params.yaml の番号を確認してください',
                throttle_duration_sec=1.0)
        except Exception as e:  # エラーでノードを落とさない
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
