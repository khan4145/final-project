#!/usr/bin/env python3
"""High-speed reactive Follow-the-Gap + Disparity Extender controller for ego_racecar.

Drives on /scan -> /drive with optional /ego_racecar/odom speed feedback for
lateral grip limiting, enabling fast lap times and safe dynamic overtaking of
the slower opp_racecar.
"""

import math
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped


class EgoFastGapNode(Node):
    """Reactive LiDAR disparity-extender and gap-follower for the main car."""

    def __init__(self):
        super().__init__('ego_fast_gap_node')

        self.declare_parameter('max_speed', 9.5)
        self.declare_parameter('min_speed', 1.8)
        self.declare_parameter('max_steering', 0.4189)
        self.declare_parameter('wheelbase', 0.3302)
        self.declare_parameter('fov_angle', 1.65)
        self.declare_parameter('max_range', 18.0)
        self.declare_parameter('disparity_threshold', 0.35)
        self.declare_parameter('car_half_width', 0.34)
        self.declare_parameter('bubble_radius', 0.45)
        self.declare_parameter('steer_smoothing', 0.50)
        self.declare_parameter('a_lat_safe', 7.2)

        self.max_speed = float(self.get_parameter('max_speed').value)
        self.min_speed = float(self.get_parameter('min_speed').value)
        self.max_steering = float(self.get_parameter('max_steering').value)
        self.wheelbase = float(self.get_parameter('wheelbase').value)
        self.fov_angle = float(self.get_parameter('fov_angle').value)
        self.max_range = float(self.get_parameter('max_range').value)
        self.disparity_threshold = float(self.get_parameter('disparity_threshold').value)
        self.car_half_width = float(self.get_parameter('car_half_width').value)
        self.bubble_radius = float(self.get_parameter('bubble_radius').value)
        self.steer_smoothing = float(self.get_parameter('steer_smoothing').value)
        self.a_lat_safe = float(self.get_parameter('a_lat_safe').value)

        self.prev_steer = 0.0
        self.current_speed = 0.0

        self.drive_pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/ego_racecar/odom', self.odom_callback, 10
        )

        self.get_logger().info(
            f'Ego fast reactive controller started (max_speed={self.max_speed:.1f} m/s)'
        )

    def odom_callback(self, msg):
        self.current_speed = abs(float(msg.twist.twist.linear.x))

    def publish_drive(self, steering, speed):
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'ego_racecar/base_link'
        msg.drive.steering_angle = float(steering)
        msg.drive.speed = float(speed)
        self.drive_pub.publish(msg)

    def _extend_disparities(self, ranges, fov_mask, angle_inc):
        """Extend closer edges at depth discontinuities to protect car width."""
        ext = ranges.copy()
        n = len(ranges)
        disp_idxs = np.where(np.abs(np.diff(ranges)) > self.disparity_threshold)[0]
        for idx in disp_idxs:
            if not (fov_mask[idx] and fov_mask[idx + 1]):
                continue
            d1, d2 = float(ranges[idx]), float(ranges[idx + 1])
            closer_d = min(d1, d2)
            if closer_d <= 0.15:
                continue
            extend_ang = math.atan2(self.car_half_width, closer_d)
            extend_beams = int(math.ceil(extend_ang / max(angle_inc, 1e-6)))
            if d1 < d2:
                end = min(n, idx + 1 + extend_beams)
                ext[idx:end] = np.minimum(ext[idx:end], d1)
            else:
                start = max(0, idx - extend_beams + 1)
                ext[start:idx + 1] = np.minimum(ext[start:idx + 1], d2)
        return ext

    def _select_best_gap(self, free, angles):
        """Find the best contiguous navigable gap balancing depth, width, and heading."""
        mask = free > 0.65
        if not np.any(mask):
            mask = free > 0.20
        if not np.any(mask):
            return None

        edges = np.diff(np.r_[False, mask, False].astype(np.int8))
        starts = np.where(edges == 1)[0]
        ends = np.where(edges == -1)[0]

        best_gap = None
        best_score = -1e9
        for s, e in zip(starts, ends):
            w = int(e - s)
            if w < 5:
                continue
            max_d = float(np.max(free[s:e]))
            mid_ang = float(angles[(s + e) // 2])
            score = max_d * 2.0 + 0.015 * w - 0.8 * abs(mid_ang)
            if score > best_score:
                best_score = score
                best_gap = (int(s), int(e))

        if best_gap is None:
            s, e = max(zip(starts, ends), key=lambda g: g[1] - g[0])
            return int(s), int(e)
        return best_gap

    def scan_callback(self, msg):
        ranges = np.asarray(msg.ranges, dtype=np.float32).copy()
        n = ranges.size
        if n == 0:
            self.publish_drive(0.0, 0.0)
            return

        angle_inc = float(msg.angle_increment)
        angles = float(msg.angle_min) + np.arange(n, dtype=np.float32) * angle_inc

        ranges[np.isinf(ranges)] = self.max_range
        ranges[np.isnan(ranges)] = 0.0
        ranges[ranges < 0.05] = 0.0
        ranges = np.clip(ranges, 0.0, self.max_range)

        fov_mask = np.abs(angles) <= self.fov_angle
        ranges[~fov_mask] = 0.0

        ext = self._extend_disparities(ranges, fov_mask, angle_inc)

        valid = np.where((ext > 0.10) & fov_mask)[0]
        if valid.size == 0:
            self.publish_drive(0.0, 0.0)
            return

        closest_idx = int(valid[np.argmin(ext[valid])])
        closest_d = float(ext[closest_idx])

        bubble_ang = math.asin(min(1.0, self.bubble_radius / max(closest_d, 0.20)))
        bubble_beams = int(bubble_ang / max(angle_inc, 1e-6))

        free = ext.copy()
        free[max(0, closest_idx - bubble_beams):min(n, closest_idx + bubble_beams + 1)] = 0.0

        gap = self._select_best_gap(free, angles)
        if gap is None:
            self.publish_drive(0.0, 0.5)
            return

        s, e = gap
        cand = np.arange(s, e)
        scores = free[cand] - 0.8 * np.abs(angles[cand])
        target_idx = int(cand[np.argmax(scores)])
        raw_steer = float(angles[target_idx])

        steer = (
            self.steer_smoothing * self.prev_steer
            + (1.0 - self.steer_smoothing) * raw_steer
        )

        # Tire-grip steering cap based on current speed to prevent lateral slip
        if self.current_speed > 2.2:
            a_cap = 9.0 if closest_d > 0.9 else 10.0
            max_grip_curv = a_cap / (self.current_speed * self.current_speed)
            max_grip_steer = math.atan(self.wheelbase * max_grip_curv)
            steer = max(-max_grip_steer, min(max_grip_steer, steer))

        steer = max(-self.max_steering, min(self.max_steering, steer))
        self.prev_steer = steer

        # Narrow forward corridor along chosen steering direction for braking
        corr = np.abs(angles - steer) <= 0.08
        corr_vals = ranges[corr]
        corr_vals = corr_vals[corr_vals > 0.05]
        fwd_clear = float(np.min(corr_vals)) if corr_vals.size > 0 else 0.0

        nose = np.abs(angles) <= 0.22
        nose_vals = ranges[nose]
        nose_vals = nose_vals[nose_vals > 0.05]
        nose_clear = float(np.min(nose_vals)) if nose_vals.size > 0 else 0.0

        v_brake = math.sqrt(max(0.0, 2.0 * 4.5 * max(0.0, fwd_clear - 0.90)))
        v_nose = math.sqrt(max(0.0, 2.0 * 5.0 * max(0.0, nose_clear - 0.65)))
        curvature = abs(math.tan(steer)) / self.wheelbase
        v_lat = math.sqrt(self.a_lat_safe / max(curvature, 0.02))

        speed = min(self.max_speed, v_brake, v_nose, v_lat)
        speed = max(self.min_speed, speed)
        if nose_clear < 0.70:
            speed = min(speed, 1.3)

        self.publish_drive(steer, speed)


def main(args=None):
    rclpy.init(args=args)
    node = EgoFastGapNode()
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
