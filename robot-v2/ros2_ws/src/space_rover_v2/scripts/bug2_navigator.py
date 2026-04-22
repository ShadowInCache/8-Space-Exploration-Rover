#!/usr/bin/env python3
"""
Bug-2 autonomous navigator for space_rover_v2 (ROS 2 Jazzy / Gazebo Ionic).

All tunable values are ROS 2 parameters — change at any time with:
    ros2 param set /bug2_navigator goal_x  3.0
    ros2 param set /bug2_navigator goal_y -2.0
    ros2 param set /bug2_navigator max_v   0.6

Goal changes take effect on the next lidar scan (~100 ms).
If in wall_follow state, the new goal is used as soon as the front clears
and the node switches back to goal_seek.

Algorithm: Bug-2 finite state machine.
  goal_seek   → drive directly toward goal; enter wall_follow when front blocked
  wall_follow → follow right wall at wall_min..wall_max until front clears
  escape      → (inline) reverse + spin if no forward progress for 8 scans
"""

import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
import numpy as np


def _yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class Bug2(Node):

    def __init__(self):
        super().__init__('bug2_navigator')

        # ── Tunable parameters (changeable at runtime via ros2 param set) ──
        self.declare_parameter('goal_x',    -3.5)
        self.declare_parameter('goal_y',     4.0)
        self.declare_parameter('max_v',      0.45)   # m/s  — forward speed
        self.declare_parameter('max_w',      1.2)    # rad/s — turn speed
        self.declare_parameter('front_obs',  0.65)   # m  — obstacle detection threshold
        self.declare_parameter('goal_tol',   0.35)   # m  — success radius
        self.declare_parameter('wall_min',   0.35)   # m  — minimum wall distance
        self.declare_parameter('wall_max',   0.80)   # m  — maximum wall distance

        self.pos   = [0.0, 0.0]
        self.yaw   = 0.0
        self.state = 'goal_seek'

        self.front = 10.0
        self.right = 10.0

        self._goal_cache = [None, None]   # tracks last logged goal for change detection
        self.prev_pos    = None
        self.no_progress = 0

        self.last_cmd = Twist()

        self.create_subscription(Odometry,  '/odom',  self._odom_cb, 10)
        self.create_subscription(LaserScan, '/scan',  self._scan_cb, 10)
        self._pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_timer(0.5, self._log_status)

        gx = float(self.get_parameter('goal_x').value)
        gy = float(self.get_parameter('goal_y').value)
        self.get_logger().info(
            f'Bug-2 navigator ready — goal=({gx:.2f}, {gy:.2f})\n'
            f'  Change speed:  ros2 param set /bug2_navigator max_v 0.6\n'
            f'  Change goal:   ros2 param set /bug2_navigator goal_x X  (then goal_y Y)')

    def _odom_cb(self, msg: Odometry):
        self.pos[0] = msg.pose.pose.position.x
        self.pos[1] = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.yaw = _yaw_from_quaternion(q.x, q.y, q.z, q.w)

    def _scan_cb(self, msg: LaserScan):
        # ── Read all parameters fresh — picks up any ros2 param set changes ──
        gx        = float(self.get_parameter('goal_x').value)
        gy        = float(self.get_parameter('goal_y').value)
        max_v     = float(self.get_parameter('max_v').value)
        max_w     = float(self.get_parameter('max_w').value)
        front_obs = float(self.get_parameter('front_obs').value)
        goal_tol  = float(self.get_parameter('goal_tol').value)
        wall_min  = float(self.get_parameter('wall_min').value)
        wall_max  = float(self.get_parameter('wall_max').value)

        # Detect goal change and log it
        if [gx, gy] != self._goal_cache:
            self.get_logger().info(f'Goal updated → ({gx:.2f}, {gy:.2f})')
            self._goal_cache = [gx, gy]

        # ── Scan indexing — dynamic, works with any angle_min/max ────────────
        # Our gpu_lidar: min=-π, max=+π, 360 samples → front at index 180.
        ranges = np.asarray(msg.ranges, dtype=float)
        ranges = np.where(np.isfinite(ranges), ranges, 10.0)

        n    = len(ranges)
        amin = msg.angle_min
        ainc = msg.angle_increment

        front_idx = int(round(-amin / ainc)) % n
        right_idx = int(round((-math.pi / 2.0 - amin) / ainc)) % n

        fi = [(front_idx + d) % n for d in range(-20, 21)]
        ri = [(right_idx + d) % n for d in range(-15, 16)]

        self.front = float(np.min(ranges[fi]))
        self.right = float(np.min(ranges[ri]))

        cmd  = Twist()
        dist = math.hypot(gx - self.pos[0], gy - self.pos[1])

        # ── Progress check ────────────────────────────────────────────────
        if self.prev_pos is not None:
            moved = math.hypot(self.pos[0] - self.prev_pos[0],
                               self.pos[1] - self.prev_pos[1])
            self.no_progress = (self.no_progress + 1) if moved < 0.03 else 0
        self.prev_pos = self.pos.copy()

        # ── Goal reached ──────────────────────────────────────────────────
        if dist < goal_tol:
            self.get_logger().info('GOAL REACHED — stopping')
            self._pub.publish(cmd)
            return

        # ── goal_seek state ───────────────────────────────────────────────
        if self.state == 'goal_seek':
            if self.front < front_obs:
                self.state = 'wall_follow'
                self.get_logger().info('switch → wall_follow')
                return

            angle = math.atan2(gy - self.pos[1], gx - self.pos[0])
            err   = _wrap(angle - self.yaw)
            cmd.linear.x  = max_v
            cmd.angular.z = max_w * err

        # ── wall_follow state ─────────────────────────────────────────────
        else:
            if self.no_progress > 8:
                self.get_logger().warn('ESCAPE behaviour — reversing')
                cmd.linear.x  = -0.2
                cmd.angular.z =  1.2
                self._pub.publish(cmd)
                return

            if self.front < 0.40:
                cmd.linear.x  = -0.1
                cmd.angular.z =  1.0
            elif self.right > wall_max:
                cmd.linear.x  =  0.25
                cmd.angular.z = -0.6
            elif self.right < wall_min:
                cmd.linear.x  =  0.25
                cmd.angular.z =  0.6
            else:
                cmd.linear.x  =  0.35
                cmd.angular.z =  0.0

            if self.front > 1.2:
                self.state = 'goal_seek'
                self.get_logger().info('switch → goal_seek')

        self.last_cmd = cmd
        self._pub.publish(cmd)

    def _log_status(self):
        gx   = float(self.get_parameter('goal_x').value)
        gy   = float(self.get_parameter('goal_y').value)
        dist = math.hypot(gx - self.pos[0], gy - self.pos[1])
        self.get_logger().info(
            f'state={self.state} '
            f'pos=({self.pos[0]:.2f},{self.pos[1]:.2f}) '
            f'goal=({gx:.2f},{gy:.2f}) dist={dist:.2f} '
            f'front={self.front:.2f} right={self.right:.2f} '
            f'v={self.last_cmd.linear.x:.2f} '
            f'w={self.last_cmd.angular.z:.2f} '
            f'stuck={self.no_progress}')


def main(args=None):
    rclpy.init(args=args)
    node = Bug2()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
