#!/usr/bin/python3
"""
uatv_steering.py
----------------
Subscribes to /cmd_vel (Twist) and computes:
  - Ackermann steering angles for rsj (right) and lsj (left)
  - Front wheel velocities for rwj and lwj
  - A custom_cmd_vel Twist for the diff drive (mid + rear wheels)

Robot geometry (from URDF, all in metres):
  wheelbase          : distance from front axle to diff-drive centre
  front_track        : left-to-right distance between front steering joints
  diff_wheel_sep     : left-to-right distance between diff drive wheels
  wheel_radius       : radius of all wheels
"""

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray


# ── Robot geometry constants ──────────────────────────────────────────────────
WHEELBASE       = 1.572   # m  front axle to diff-drive centre
FRONT_TRACK     = 0.822   # m  between front steering joint centres
DIFF_WHEEL_SEP  = 1.256   # m  between diff drive wheel centres
WHEEL_RADIUS    = 0.31    # m  all wheels

# Asymmetric steering limits (rad)
# 60 deg = 1.0472 rad outward, 42 deg = 0.7330 rad inward
# rsj (right): CCW positive = outward, CW negative = inward
RSJ_MAX =  1.0472   # 60 deg outward
RSJ_MIN = -0.7330   # 42 deg inward
# lsj (left):  CCW positive = inward,  CW negative = outward
LSJ_MAX =  0.7330   # 42 deg inward
LSJ_MIN = -1.0472   # 60 deg outward

# Maximum |w|/|v| ratio derived from geometry:
# At max right turn, inner wheel (rsj) hits 42 deg at R = WB/tan(42°) + half_track = 1.335 m
# w_max = v / R_min  →  |w|/|v| <= 1/1.335 = 0.7491 rad/m
MIN_TURN_RADIUS = 1.335   # m   — binding constraint: inner wheel at 42 deg
MAX_W_PER_V     = 1.0 / MIN_TURN_RADIUS  # 0.7491 rad/m
# ─────────────────────────────────────────────────────────────────────────────


class UATVSteering(Node):

    def __init__(self):
        super().__init__('uatv_steering')

        # Subscriber
        self.sub_cmd = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_callback, 10)

        # Publishers
        self.pub_custom_cmd   = self.create_publisher(Twist,            '/custom_cmd_vel',                              10)
        self.pub_steer_pos    = self.create_publisher(Float64MultiArray, '/steering_position_controller/commands',       10)
        self.pub_front_vel    = self.create_publisher(Float64MultiArray, '/front_wheel_velocity_controller/commands',    10)

        self.get_logger().info('UATV steering node started')

    def cmd_callback(self, msg: Twist):
        v   = msg.linear.x   # desired forward speed  [m/s]
        w   = msg.angular.z  # desired yaw rate       [rad/s]

        # ── 0. Cap angular velocity to geometry limit ─────────────────────────
        # |w| must not exceed MAX_W_PER_V * |v|, otherwise the inner wheel
        # would exceed its 42 deg inward limit (binding constraint).
        # At zero speed we allow w through unchanged (pivot/spin in place).
        if abs(v) > 1e-6:
            w_max = MAX_W_PER_V * abs(v)
            w = max(-w_max, min(w_max, w))

        # ── 1. Ackermann steering angles ──────────────────────────────────────
        # For a car-like robot:
        #   tan(steer_centre) = wheelbase / turning_radius
        #   turning_radius    = v / w  (when w != 0)
        #
        # Inner / outer wheels use the offset from the centreline (FRONT_TRACK/2)
        #
        if abs(w) < 1e-6:
            # Straight line — zero steer
            steer_right = 0.0
            steer_left  = 0.0
        else:
            # Signed turning radius from the vehicle centreline
            R = v / w  # positive R → turning left

            half_track = FRONT_TRACK / 2.0

            # Ackermann: inner wheel turns more than outer
            steer_right = math.atan(WHEELBASE / (R - half_track))
            steer_left  = math.atan(WHEELBASE / (R + half_track))

            # Clamp to per-joint asymmetric limits
            steer_right = max(RSJ_MIN, min(RSJ_MAX, steer_right))
            steer_left  = max(LSJ_MIN, min(LSJ_MAX, steer_left))

        # ── 2. Front wheel angular velocities ────────────────────────────────
        # omega = v_wheel / wheel_radius
        # Each front wheel travels a slightly different arc radius
        if abs(w) < 1e-6:
            omega_right = v / WHEEL_RADIUS
            omega_left  = v / WHEEL_RADIUS
        else:
            R = v / w
            half_track = FRONT_TRACK / 2.0

            # Arc radius at each front wheel hub
            r_right = math.hypot(WHEELBASE, R - half_track)
            r_left  = math.hypot(WHEELBASE, R + half_track)

            # Speed at each wheel = |w| * arc_radius, sign follows v
            sign = math.copysign(1.0, v) if abs(v) > 1e-6 else math.copysign(1.0, w)
            omega_right = sign * abs(w) * r_right / WHEEL_RADIUS
            omega_left  = sign * abs(w) * r_left  / WHEEL_RADIUS

        # ── 3. Diff drive custom_cmd_vel ─────────────────────────────────────
        # Pass linear.x and angular.z straight through — the diff drive plugin
        # handles the left/right speed split internally using DIFF_WHEEL_SEP.
        custom_cmd = Twist()
        custom_cmd.linear.x  = v
        custom_cmd.angular.z = w

        # ── 4. Publish ────────────────────────────────────────────────────────
        # Steering positions: [rsj, lsj]
        steer_msg = Float64MultiArray()
        steer_msg.data = [steer_right, steer_left]

        # Front wheel velocities: [rwj, lwj]
        vel_msg = Float64MultiArray()
        vel_msg.data = [omega_right, omega_left]

        self.pub_custom_cmd.publish(custom_cmd)
        self.pub_steer_pos.publish(steer_msg)
        self.pub_front_vel.publish(vel_msg)

        self.get_logger().debug(
            f'v={v:.2f} w={w:.2f} | '
            f'steer R={math.degrees(steer_right):.1f}° L={math.degrees(steer_left):.1f}° | '
            f'front ω R={omega_right:.2f} L={omega_left:.2f} rad/s'
        )


def main(args=None):
    rclpy.init(args=args)
    node = UATVSteering()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
