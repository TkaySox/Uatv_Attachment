#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped

MAX_SPEED = 9.72
MAX_ANGULAR = 1.0

class TwistToAckermann(Node):
    def __init__(self):
        super().__init__('twist_to_ackermann')
        self.sub = self.create_subscription(Twist, '/cmd_vel', self.callback, 10)
        self.pub = self.create_publisher(TwistStamped, '/ackermann_steering_controller/reference', 10)
        self.get_logger().info('Twist to Ackermann converter started')

    def callback(self, msg):
        out = TwistStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'base_footprint'
        out.twist.linear.x = max(-MAX_SPEED, min(MAX_SPEED, msg.linear.x))
        out.twist.angular.z = max(-MAX_ANGULAR, min(MAX_ANGULAR, msg.angular.z))
        self.pub.publish(out)

def main(args=None):
    rclpy.init(args=args)
    node = TwistToAckermann()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
