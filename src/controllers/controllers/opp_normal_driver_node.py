#!/usr/bin/env python3
"""Normal-speed Pure Pursuit + safety-braking driver for the secondary car (opp_racecar).

Reads /opp_racecar/odom and /opp_scan and publishes /opp_drive so the secondary car
drives cleanly around Catalunya at normal speed as a dynamic overtaking target.
"""

import csv
import math
import os

import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped


def resolve_default_path_file():
    """Locate Catalunya_centerline.csv across installed share or source tree."""
    candidates = []
    try:
        from ament_index_python.packages import get_package_share_directory
        share_dir = get_package_share_directory('controllers')
        candidates.append(os.path.join(share_dir, 'waypoints', 'Catalunya_centerline.csv'))
    except Exception:
        pass

    here = os.path.dirname(os.path.abspath(__file__))
    candidates.extend([
        os.path.join(here, 'Catalunya_centerline.csv'),
        os.path.abspath(os.path.join(here, '../../waypoints/Catalunya_centerline.csv')),
        '/home/khan/F1Tenth-Repository/src/waypoints/Catalunya_centerline.csv',
        '/home/khan/F1Tenth-Repository/final_exam/Catalunya_centerline.csv',
    ])
    for p in candidates:
        if os.path.isfile(p):
            return p
    return candidates[-1]


class OppNormalDriverNode(Node):
    """Normal-speed centerline tracker for opp_racecar."""

    def __init__(self):
        super().__init__('opp_normal_driver_node')

        self.declare_parameter('path_file', resolve_default_path_file())
        self.declare_parameter('lookahead', 1.6)
        self.declare_parameter('wheelbase', 0.3302)
        self.declare_parameter('max_steering', 0.4189)
        self.declare_parameter('straight_speed', 2.8)
        self.declare_parameter('corner_speed', 2.2)
        self.declare_parameter('control_period', 0.02)

        self.lookahead = float(self.get_parameter('lookahead').value)
        self.wheelbase = float(self.get_parameter('wheelbase').value)
        self.max_steering = float(self.get_parameter('max_steering').value)
        self.straight_speed = float(self.get_parameter('straight_speed').value)
        self.corner_speed = float(self.get_parameter('corner_speed').value)
        control_period = max(0.004, float(self.get_parameter('control_period').value))

        path_file = self.get_parameter('path_file').value
        self.path = self._load_path(path_file)
        self.n_pts = len(self.path)

        self.x = None
        self.y = None
        self.yaw = None
        self.front_clear = 10.0

        self.drive_pub = self.create_publisher(AckermannDriveStamped, '/opp_drive', 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/opp_racecar/odom', self.odom_callback, 10
        )
        self.scan_sub = self.create_subscription(
            LaserScan, '/opp_scan', self.scan_callback, 10
        )

        self.timer = self.create_timer(control_period, self.control_loop)
        self.get_logger().info(
            f'Opp normal driver started with {self.n_pts} waypoints '
            f'(speed={self.straight_speed:.1f}/{self.corner_speed:.1f} m/s)'
        )

    @staticmethod
    def _load_path(path_file):
        pts = []
        with open(path_file, 'r') as f:
            reader = csv.DictReader(f)
            for row in reader:
                pts.append((float(row['x']), float(row['y'])))
        if len(pts) < 10:
            raise RuntimeError(f'Waypoint file {path_file} has too few points ({len(pts)})')
        return np.asarray(pts, dtype=np.float64)

    def odom_callback(self, msg):
        self.x = float(msg.pose.pose.position.x)
        self.y = float(msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        sin_yaw = 2.0 * (q.w * q.z + q.x * q.y)
        cos_yaw = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.yaw = math.atan2(sin_yaw, cos_yaw)

    def scan_callback(self, msg):
        ranges = np.asarray(msg.ranges, dtype=np.float32)
        if ranges.size == 0:
            return
        angles = float(msg.angle_min) + np.arange(ranges.size) * float(msg.angle_increment)
        front = ranges[np.abs(angles) <= 0.30]
        valid = front[np.isfinite(front) & (front > 0.05)]
        self.front_clear = float(np.min(valid)) if valid.size > 0 else 10.0

    def publish_drive(self, steering, speed):
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'opp_racecar/base_link'
        msg.drive.steering_angle = float(steering)
        msg.drive.speed = float(speed)
        self.drive_pub.publish(msg)

    def control_loop(self):
        if self.x is None or self.y is None or self.yaw is None:
            # Publish initial 0 command so gym_bridge begins stepping immediately
            self.publish_drive(0.0, 0.0)
            return

        dists = np.hypot(self.path[:, 0] - self.x, self.path[:, 1] - self.y)
        nearest = int(np.argmin(dists))

        acc = 0.0
        idx = nearest
        for _ in range(self.n_pts):
            nxt = (idx + 1) % self.n_pts
            acc += math.hypot(
                self.path[nxt, 0] - self.path[idx, 0],
                self.path[nxt, 1] - self.path[idx, 1],
            )
            idx = nxt
            if acc >= self.lookahead:
                break

        tx, ty = float(self.path[idx, 0]), float(self.path[idx, 1])
        dx = tx - self.x
        dy = ty - self.y
        lx = math.cos(self.yaw) * dx + math.sin(self.yaw) * dy
        ly = -math.sin(self.yaw) * dx + math.cos(self.yaw) * dy
        dist_sq = lx * lx + ly * ly

        if dist_sq < 0.01:
            steer = 0.0
        else:
            steer = math.atan(self.wheelbase * (2.0 * ly / dist_sq))
        steer = max(-self.max_steering, min(self.max_steering, steer))

        speed = self.straight_speed if abs(steer) < 0.15 else self.corner_speed
        if self.front_clear < 0.90:
            speed = min(speed, 0.8)

        self.publish_drive(steer, speed)


def main(args=None):
    rclpy.init(args=args)
    node = OppNormalDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_drive(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
