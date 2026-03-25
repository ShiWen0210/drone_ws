import asyncio
from threading import Thread

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped

from mavsdk import System


class Px4Bridge(Node):
    def __init__(self):
        super().__init__("px4_bridge_py")
        self.pub = self.create_publisher(PoseStamped, "px4/pose", 10)

    def publish_pose(self, lat, lon, rel_alt):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        # NOTE: using lat/lon directly as x/y is a placeholder — convert to local frame in real system
        msg.pose.position.x = float(lat)
        msg.pose.position.y = float(lon)
        msg.pose.position.z = float(rel_alt)
        self.pub.publish(msg)


async def mavsdk_task(node: Px4Bridge, device: str, baud: int):
    drone = System()
    address = f"serial://{device}:{baud}"
    node.get_logger().info(f"Connecting to MAVSDK on {address}")
    await drone.connect(system_address=address)

    # wait for connection
    async for state in drone.core.connection_state():
        if state.is_connected:
            node.get_logger().info("MAVSDK: connected")
            break
        await asyncio.sleep(0.1)

    # stream position and publish
    async for position in drone.telemetry.position():
        # position has latitude_deg, longitude_deg, relative_altitude_m
        node.publish_pose(position.latitude_deg, position.longitude_deg, position.relative_altitude_m)
        await asyncio.sleep(0.01)


def main(args=None):
    import sys
    if len(sys.argv) >= 3:
        device = sys.argv[1]
        baud = int(sys.argv[2])
    else:
        device = "/dev/ttyUSB0"
        baud = 921600

    rclpy.init()
    node = Px4Bridge()

    # run rclpy executor in background
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node)
    t = Thread(target=executor.spin, daemon=True)
    t.start()

    try:
        asyncio.run(mavsdk_task(node, device, baud))
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down px4_bridge_py")
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
