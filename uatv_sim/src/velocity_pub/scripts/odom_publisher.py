#!/usr/bin/env python3
"""
Pure differential-drive odometry from rear wheel state interfaces.

Uses the same kinematic model as ros2_control diff_drive_controller:
  - Wheel POSITIONS for linear distance and heading (Runge-Kutta 2nd order)
  - Wheel VELOCITIES for instantaneous twist
  - NO IMU dependency — robot_localization EKF handles sensor fusion

Publishes:
  /odom_fused  (nav_msgs/Odometry)

Does NOT publish TF — robot_localization EKF owns odom->base_footprint.
"""

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
import math

# Robot geometry
WHEEL_RADIUS = 0.31       # metres
TRACK_WIDTH  = 1.256      # rear axle track (metres)


class DiffDriveOdom(Node):
    def __init__(self):
        super().__init__('odom_publisher')

        # ── pose state ──
        self.x       = 0.0
        self.y       = 0.0
        self.heading = 0.0    # from wheel kinematics (radians)

        # previous wheel positions (joint angle in radians)
        self.prev_pos_right = None
        self.prev_pos_left  = None
        self.initialised = False

        # ── subscriber ──
        self.create_subscription(JointState, '/joint_states', self._joint_cb, 10)

        # ── publisher ──
        self.odom_pub = self.create_publisher(Odometry, '/odom_fused', 10)

        self.get_logger().info(
            f'Pure wheel odom started  '
            f'R={WHEEL_RADIUS}m  track={TRACK_WIDTH}m  '
            f'(EKF will fuse with IMU)')

    # ------------------------------------------------------------------ #
    #  Joint-state callback — diff-drive kinematics
    # ------------------------------------------------------------------ #
    def _joint_cb(self, msg: JointState):
        # ---- locate rear traction joints ----
        try:
            ri = msg.name.index('rrj')
            li = msg.name.index('rlj')
        except ValueError:
            return

        pos_right = msg.position[ri]
        pos_left  = msg.position[li]
        vel_right = msg.velocity[ri]
        vel_left  = msg.velocity[li]

        # ---- first reading — store baseline, no delta yet ----
        if not self.initialised:
            self.prev_pos_right = pos_right
            self.prev_pos_left  = pos_left
            self.initialised = True
            self.get_logger().info('Wheel positions initialised')
            return

        # ---- arc distances since last tick ----
        d_right = (pos_right - self.prev_pos_right) * WHEEL_RADIUS
        d_left  = (pos_left  - self.prev_pos_left)  * WHEEL_RADIUS

        self.prev_pos_right = pos_right
        self.prev_pos_left  = pos_left

        # ---- diff-drive kinematics ----
        # Same math as diff_drive_controller::integrate_runge_kutta_2
        d_centre = (d_right + d_left) / 2.0
        d_theta  = (d_right - d_left) / TRACK_WIDTH

        # Runge-Kutta 2nd order (midpoint method)
        heading_mid = self.heading + d_theta / 2.0
        self.x       += d_centre * math.cos(heading_mid)
        self.y       += d_centre * math.sin(heading_mid)
        self.heading += d_theta

        # normalise heading to [-pi, pi]
        self.heading = math.atan2(
            math.sin(self.heading), math.cos(self.heading))

        # ---- instantaneous twist from wheel velocities ----
        v_linear  = (vel_right + vel_left) / 2.0 * WHEEL_RADIUS
        v_angular = (vel_right - vel_left) / TRACK_WIDTH * WHEEL_RADIUS

        # ---- build Odometry message ----
        stamp = msg.header.stamp

        odom = Odometry()
        odom.header.stamp    = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id  = 'base_footprint'

        # pose
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.x = 0.0
        odom.pose.pose.orientation.y = 0.0
        odom.pose.pose.orientation.z = math.sin(self.heading / 2.0)
        odom.pose.pose.orientation.w = math.cos(self.heading / 2.0)

        # pose covariance (6x6 row-major, indices: x=0, y=7, z=14, roll=21, pitch=28, yaw=35)
        odom.pose.covariance[0]  = 0.01   # x variance
        odom.pose.covariance[7]  = 0.01   # y variance
        odom.pose.covariance[14] = 1e6    # z (not measured, very uncertain)
        odom.pose.covariance[21] = 1e6    # roll (not measured)
        odom.pose.covariance[28] = 1e6    # pitch (not measured)
        odom.pose.covariance[35] = 0.03   # yaw variance

        # twist
        odom.twist.twist.linear.x  = v_linear
        odom.twist.twist.linear.y  = 0.0
        odom.twist.twist.angular.z = v_angular

        # twist covariance
        odom.twist.covariance[0]  = 0.01   # vx variance
        odom.twist.covariance[7]  = 1e6    # vy (not measured)
        odom.twist.covariance[14] = 1e6    # vz (not measured)
        odom.twist.covariance[21] = 1e6    # roll rate (not measured)
        odom.twist.covariance[28] = 1e6    # pitch rate (not measured)
        odom.twist.covariance[35] = 0.03   # yaw rate variance

        self.odom_pub.publish(odom)

        self.get_logger().info(
            f'x={self.x:.3f} y={self.y:.3f} '
            f'yaw={math.degrees(self.heading):.1f}° '
            f'v={v_linear:.3f} m/s  '
            f'ω={math.degrees(v_angular):.1f}°/s',
            throttle_duration_sec=1.0)


def main(args=None):
    rclpy.init(args=args)
    node = DiffDriveOdom()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
