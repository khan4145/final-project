#!/usr/bin/env python3
"""Parameterised Pure Pursuit controller for any secondary F1TENTH car."""
import csv
import math
import os
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped


def default_path():
    try:
        from ament_index_python.packages import get_package_share_directory
        candidate = os.path.join(get_package_share_directory('controllers'), 'waypoints', 'Catalunya_centerline.csv')
        if os.path.isfile(candidate):
            return candidate
    except Exception:
        pass
    return '/home/khan/F1Tenth-Repository/src/waypoints/Catalunya_centerline.csv'


class NormalDriver(Node):
    def __init__(self):
        super().__init__('multi_agent_normal_driver')
        defaults = {
            'odom_topic': '/opp_racecar/odom', 'scan_topic': '/opp_scan',
            'drive_topic': '/opp_drive', 'frame_id': 'opp_racecar/base_link',
            'path_file': default_path(), 'lookahead': 1.5, 'wheelbase': 0.3302,
            'max_steering': 0.4189, 'straight_speed': 2.2,
            'corner_speed': 1.8, 'obstacle_distance': 1.0,
        }
        for k, v in defaults.items():
            self.declare_parameter(k, v)
        self.odom_topic = self.get_parameter('odom_topic').value
        self.scan_topic = self.get_parameter('scan_topic').value
        self.drive_topic = self.get_parameter('drive_topic').value
        self.frame_id = self.get_parameter('frame_id').value
        self.lookahead = float(self.get_parameter('lookahead').value)
        self.wheelbase = float(self.get_parameter('wheelbase').value)
        self.max_steering = float(self.get_parameter('max_steering').value)
        self.straight_speed = float(self.get_parameter('straight_speed').value)
        self.corner_speed = float(self.get_parameter('corner_speed').value)
        self.obstacle_distance = float(self.get_parameter('obstacle_distance').value)
        self.path = self._load_path(self.get_parameter('path_file').value)
        self.x = self.y = self.yaw = None
        self.front_clear = 10.0
        self.pub = self.create_publisher(AckermannDriveStamped, self.drive_topic, 10)
        self.create_subscription(Odometry, self.odom_topic, self.odom_cb, 10)
        self.create_subscription(LaserScan, self.scan_topic, self.scan_cb, 10)
        self.create_timer(0.02, self.control)
        self.publish(0.0, 0.0)
        self.get_logger().info(f'Normal secondary controller: {self.odom_topic} -> {self.drive_topic}; {len(self.path)} waypoints')

    @staticmethod
    def _load_path(path):
        pts = []
        with open(path, newline='') as f:
            for row in csv.DictReader(f):
                pts.append((float(row['x']), float(row['y'])))
        if len(pts) < 10:
            raise RuntimeError(f'Waypoint file has too few points: {path}')
        return np.asarray(pts, dtype=float)

    def odom_cb(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2.0 * (q.w*q.z + q.x*q.y), 1.0 - 2.0 * (q.y*q.y + q.z*q.z))

    def scan_cb(self, msg):
        ranges = np.asarray(msg.ranges, dtype=float)
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment
        front = ranges[np.abs(angles) < 0.28]
        valid = front[np.isfinite(front) & (front > 0.05)]
        self.front_clear = float(np.min(valid)) if len(valid) else 10.0

    def publish(self, steer, speed):
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.drive.steering_angle = float(steer)
        msg.drive.speed = float(speed)
        self.pub.publish(msg)

    def control(self):
        if self.x is None:
            self.publish(0.0, 0.0)
            return
        d = np.hypot(self.path[:, 0] - self.x, self.path[:, 1] - self.y)
        idx = int(np.argmin(d))
        travelled = 0.0
        for _ in range(len(self.path)):
            nxt = (idx + 1) % len(self.path)
            travelled += float(np.linalg.norm(self.path[nxt] - self.path[idx]))
            idx = nxt
            if travelled >= self.lookahead:
                break
        dx, dy = self.path[idx, 0] - self.x, self.path[idx, 1] - self.y
        lx = math.cos(self.yaw)*dx + math.sin(self.yaw)*dy
        ly = -math.sin(self.yaw)*dx + math.cos(self.yaw)*dy
        ld2 = max(0.01, lx*lx + ly*ly)
        steer = math.atan(2.0*self.wheelbase*ly/ld2)
        steer = max(-self.max_steering, min(self.max_steering, steer))
        speed = self.straight_speed if abs(steer) < 0.15 else self.corner_speed
        if self.front_clear < self.obstacle_distance:
            speed = min(speed, 0.7)
        self.publish(steer, speed)


def main(args=None):
    rclpy.init(args=args)
    node = NormalDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
