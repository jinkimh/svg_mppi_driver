#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from ackermann_msgs.msg import AckermannDriveStamped
from sensor_msgs.msg import LaserScan


class Agent(Node):
    def __init__(self):
        super().__init__('dummy_agent')
        self.drive_pub = self.create_publisher(
            AckermannDriveStamped,
            '/drive',
            1
        )
        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            1
        )

    def scan_callback(self, scan_msg):
        drive = AckermannDriveStamped()
        drive.drive.speed = 0.0
        self.drive_pub.publish(drive)


def main(args=None):
    rclpy.init(args=args)
    dummy_agent = Agent()
    rclpy.spin(dummy_agent)
    dummy_agent.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
