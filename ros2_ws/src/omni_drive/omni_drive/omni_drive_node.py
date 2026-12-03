"""/cmd_vel を受けて最新値を保持し、一定周期で /wheel_cmd を出す（仕様書 §5.3）。"""

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

from omni_drive.kinematics_math import inverse_kinematics


class OmniDriveNode(Node):

    def __init__(self):
        super().__init__('omni_drive_node')
        # 値はすべて params.yaml から読む（ここには既定値を書かない）
        self.declare_parameter('wheel_radius', rclpy.Parameter.Type.DOUBLE)
        self.declare_parameter('wheel_base_L', rclpy.Parameter.Type.DOUBLE)
        self.declare_parameter('wheel_angles_deg', rclpy.Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter('publish_rate', rclpy.Parameter.Type.DOUBLE)

        self.wheel_radius = self.get_parameter('wheel_radius').value
        self.wheel_base_l = self.get_parameter('wheel_base_L').value
        self.wheel_angles_deg = list(self.get_parameter('wheel_angles_deg').value)
        publish_rate = self.get_parameter('publish_rate').value

        # /cmd_vel がまだ届いていない間は 0 を出す
        self.latest = Twist()

        self.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, 10)
        self.pub = self.create_publisher(Float32MultiArray, '/wheel_cmd', 10)
        self.create_timer(1.0 / publish_rate, self.on_timer)

        self.get_logger().info(
            f'r={self.wheel_radius} L={self.wheel_base_l} '
            f'angles={self.wheel_angles_deg} rate={publish_rate}Hz')

    def on_cmd_vel(self, msg):
        self.latest = msg

    def on_timer(self):
        try:
            t = self.latest
            wheels = inverse_kinematics(
                t.linear.x, t.linear.y, t.angular.z,
                self.wheel_angles_deg, self.wheel_base_l, self.wheel_radius)
            msg = Float32MultiArray()
            msg.data = [float(w) for w in wheels]
            self.pub.publish(msg)
        except Exception as e:  # エラーでノードを落とさない
            self.get_logger().error(
                f'/wheel_cmd の計算・送信に失敗: {e}', throttle_duration_sec=1.0)


def main(args=None):
    rclpy.init(args=args)
    node = OmniDriveNode()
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
