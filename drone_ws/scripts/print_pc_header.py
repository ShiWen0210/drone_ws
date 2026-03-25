#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
import time


class PCHeaderReader(Node):
    def __init__(self):
        super().__init__('pc_header_reader')
        self.received = False
        self.header_info = None
        self.sub = self.create_subscription(PointCloud2, '/unilidar/cloud', self.cb, 10)

    def cb(self, msg: PointCloud2):
        fields = [(f.name, f.offset, f.datatype, f.count) for f in msg.fields]
        self.header_info = {
            'frame_id': msg.header.frame_id,
            'width': msg.width,
            'height': msg.height,
            'point_step': msg.point_step,
            'row_step': msg.row_step,
            'fields': fields,
        }
        self.get_logger().info(f"Received PointCloud2 header: frame_id={msg.header.frame_id}, width={msg.width}, height={msg.height}")
        self.received = True


def main(timeout_s: float = 6.0):
    rclpy.init()
    node = PCHeaderReader()
    start = time.time()
    try:
        while rclpy.ok() and not node.received and (time.time() - start) < timeout_s:
            rclpy.spin_once(node, timeout_sec=0.5)
        if node.received:
            info = node.header_info
            print(f"PointCloud2 header: frame_id={info['frame_id']}, width={info['width']}, height={info['height']}, point_step={info['point_step']}, row_step={info['row_step']}")
            print(f"fields={info['fields']}")
        else:
            print('No PointCloud2 message received within timeout')
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        rclpy.shutdown()


if __name__ == '__main__':
    main()
