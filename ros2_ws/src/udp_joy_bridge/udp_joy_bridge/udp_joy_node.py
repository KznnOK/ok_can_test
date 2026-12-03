"""Windows 側から UDP で届くゲームパッド入力を ROS 2 の /joy に流すノード。

WSL2 では Windows の Bluetooth ゲームパッドを直接 /dev/input/js0 として
認識できないため、Windows 側の ds4_udp_sender.py から UDP で受ける。
"""

import json
import socket

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy


class UdpJoyNode(Node):
    def __init__(self):
        super().__init__('udp_joy_node')
        self.declare_parameter('listen_host', '0.0.0.0')
        self.declare_parameter('listen_port', 5005)
        self.declare_parameter('deadzone', 0.05)

        host = self.get_parameter('listen_host').get_parameter_value().string_value
        port = self.get_parameter('listen_port').get_parameter_value().integer_value
        self.deadzone = self.get_parameter('deadzone').get_parameter_value().double_value

        self.pub = self.create_publisher(Joy, '/joy', 10)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((host, port))
        self.sock.setblocking(False)

        self.get_logger().info(f'UDP /joy 受信を開始しました ({host}:{port})')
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
                self.get_logger().warning(f'UDP 受信エラー: {exc}')
                break

        if latest is None:
            return

        try:
            payload = json.loads(latest.decode('utf-8'))
            raw_axes = payload.get('axes', [])
            raw_buttons = payload.get('buttons', [])
        except (UnicodeDecodeError, json.JSONDecodeError) as exc:
            self.get_logger().warning(f'不正な UDP パケットを無視しました: {exc}')
            return

        axes = []
        for val in raw_axes:
            f = float(val)
            if abs(f) < self.deadzone:
                f = 0.0
            axes.append(f)

        msg = Joy()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.axes = axes
        msg.buttons = [int(b) for b in raw_buttons]
        self.pub.publish(msg)

    def destroy_node(self):
        try:
            self.sock.close()
        except OSError:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = UdpJoyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
