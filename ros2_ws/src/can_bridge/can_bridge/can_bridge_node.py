"""/wheel_cmd を受けるたびに CAN の速度指令フレームを1つ送る（仕様書 §5.4）。

送信だけで、受信はしない。CAN を触るのはこのノードだけ。
can0 が無い・送信に失敗したときは、落ちずにログを出し、1秒ごとに開き直す。
"""

import can
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

from can_bridge.can_protocol import pack_wheel_cmd


class CanBridgeNode(Node):

    def __init__(self):
        super().__init__('can_bridge_node')
        # 値はすべて params.yaml から読む（ここには既定値を書かない）
        self.declare_parameter('can_interface', rclpy.Parameter.Type.STRING)
        self.declare_parameter('cmd_id', rclpy.Parameter.Type.INTEGER)
        self.declare_parameter('cmd_scale', rclpy.Parameter.Type.INTEGER)
        self.declare_parameter('wheel_signs', rclpy.Parameter.Type.INTEGER_ARRAY)
        self.declare_parameter('reopen_period', rclpy.Parameter.Type.DOUBLE)

        self.channel = self.get_parameter('can_interface').value
        self.cmd_id = self.get_parameter('cmd_id').value
        self.cmd_scale = self.get_parameter('cmd_scale').value
        self.wheel_signs = list(self.get_parameter('wheel_signs').value)
        reopen_period = self.get_parameter('reopen_period').value

        self.get_logger().info(
            f'interface={self.channel} id=0x{self.cmd_id:X} '
            f'scale={self.cmd_scale} wheel_signs={self.wheel_signs}')

        self.bus = None
        self.open_bus()
        # bus が開いていないときだけ開き直す
        self.create_timer(reopen_period, self.open_bus)
        self.create_subscription(Float32MultiArray, '/wheel_cmd', self.on_cmd, 10)

    def open_bus(self):
        if self.bus is not None:
            return
        try:
            self.bus = can.Bus(interface='socketcan', channel=self.channel)
            self.get_logger().info(f'{self.channel} を開きました')
        except Exception as e:
            self.bus = None
            self.get_logger().error(
                f'{self.channel} を開けません（1秒ごとに開き直します）: {e}',
                throttle_duration_sec=5.0)

    def close_bus(self):
        if self.bus is None:
            return
        try:
            self.bus.shutdown()
        except Exception:
            pass
        self.bus = None

    def on_cmd(self, msg):
        try:
            values = list(msg.data)
            if len(values) != 4 or len(self.wheel_signs) != 4:
                self.get_logger().error(
                    f'/wheel_cmd の要素数が 4 ではありません（{len(values)} 個）。捨てます',
                    throttle_duration_sec=1.0)
                return

            # モーター配線で逆に回る車輪はここで直す
            signed = [v * s for v, s in zip(values, self.wheel_signs)]
            data, clipped = pack_wheel_cmd(signed, self.cmd_scale)
            if clipped:
                self.get_logger().warn(
                    f'int16 の範囲を超えたので端に切り詰めました: {signed}',
                    throttle_duration_sec=1.0)
        except Exception as e:
            self.get_logger().error(f'フレームを作れません: {e}', throttle_duration_sec=1.0)
            return

        if self.bus is None:
            self.get_logger().warn(
                f'{self.channel} が開いていないので送れません', throttle_duration_sec=1.0)
            return

        try:
            self.bus.send(can.Message(
                arbitration_id=self.cmd_id, data=data, is_extended_id=False))
        except Exception as e:
            self.get_logger().error(
                f'送信に失敗（{self.channel} を閉じて開き直します）: {e}',
                throttle_duration_sec=1.0)
            self.close_bus()

    def destroy_node(self):
        self.close_bus()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CanBridgeNode()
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
