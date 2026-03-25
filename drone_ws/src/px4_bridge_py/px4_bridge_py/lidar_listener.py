import sys
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2


class LidarListener(Node):
    def __init__(self, topic: str, max_msgs: int = 5):
        super().__init__('lidar_listener')
        self.count = 0
        self.max_msgs = max_msgs
        self.sub = self.create_subscription(PointCloud2, topic, self._cb, 10)
        self.get_logger().info(f"Subscribed to '{topic}', will print {max_msgs} messages")

    def _cb(self, msg: PointCloud2):
        self.count += 1
        # Print a compact summary of the PointCloud2 message
        frame = msg.header.frame_id if hasattr(msg, 'header') else 'unknown'
        data_len = len(msg.data) if msg.data is not None else 0
        self.get_logger().info(f"Msg {self.count}: frame={frame} width={msg.width} height={msg.height} data_len={data_len}")
        if self.count >= self.max_msgs:
            self.get_logger().info('Received requested number of messages, shutting down')
            rclpy.shutdown()


def main(argv=None):
    if argv is None:
        argv = sys.argv
    rclpy.init(args=argv)

    # CLI: topic (default '/points'), max_msgs (default 5)
    topic = '/points'
    max_msgs = 5
    if len(argv) >= 2:
        topic = argv[1]
    if len(argv) >= 3:
        try:
            max_msgs = int(argv[2])
        except Exception:
            pass

    node = LidarListener(topic, max_msgs)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        rclpy.shutdown()


if __name__ == '__main__':
    main()
