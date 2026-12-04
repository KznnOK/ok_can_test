"""Windows 側から UDP で届く IMU ヨー角・操縦モードを ROS 2 トピックへ流すノード。"""

import json
import socket

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32


class UdpImuNode(Node):
    def __init__(self):
        super().__init__('udp_imu_node')
        self.declare_parameter('listen_host', '0.0.0.0')
        self.declare_parameter('listen_port', 5006)

        host = self.get_parameter('listen_host').get_parameter_value().string_value
        port = self.get_parameter('listen_port').get_parameter_value().integer_value

        self.pub_yaw = self.create_publisher(Float32, '/imu/yaw', 10)
        self.pub_mode = self.create_publisher(Bool, '/teleop/field_centric', 10)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((host, port))
        self.sock.setblocking(False)

        self.get_logger().info(f'UDP /imu/yaw 受信を開始しました ({host}:{port})')
        self.create_timer(0.01, self.poll_udp)

    def poll_udp(self):
        latest = None
        while True:
            try:
                data, _ = self.sock.recvfrom(4096)
                latest = data
            except BlockingIOError:
                break
            except OSError as exc:
                self.get_logger().warning(f'UDP IMU 受信エラー: {exc}')
                break

        if latest is None:
            return

        try:
            payload = json.loads(latest.decode('utf-8'))
        except (UnicodeDecodeError, json.JSONDecodeError) as exc:
            self.get_logger().warning(f'不正な UDP IMU パケットを無視しました: {exc}')
            return

        if 'yaw_rad' in payload:
            msg = Float32()
            msg.data = float(payload['yaw_rad'])
            self.pub_yaw.publish(msg)

        if 'field_centric' in payload:
            m = Bool()
            m.data = bool(payload['field_centric'])
            self.pub_mode.publish(m)

    def destroy_node(self):
        try:
            self.sock.close()
        except OSError:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = UdpImuNode()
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
