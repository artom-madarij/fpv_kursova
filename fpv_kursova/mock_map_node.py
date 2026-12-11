#!/usr/bin/env python3
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile


class MockMapNode(Node):
    def __init__(self):
        super().__init__('mock_map_node')
        qos = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(OccupancyGrid, '/map', qos)
        self.msg = OccupancyGrid()
        self.msg.header.frame_id = 'map'
        self.msg.info.resolution = 0.1
        self.msg.info.width = self.msg.info.height = 200
        self.msg.info.origin.position.x = -15.0
        self.msg.info.origin.position.y = -5.0

        data = [0] * (200 * 200)
        for gy in range(45, 55):
            for gx in (95, 96):
                data[gy * 200 + gx] = 100
        self.msg.data = data
        self.create_timer(0.5, self.publish_map)
        self.get_logger().info("Mock map started, publishing every 0.5 s")

    def publish_map(self):
        self.msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(self.msg)


def main(args=None):
    rclpy.init(args=args)
    node = MockMapNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
