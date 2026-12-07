#!/usr/bin/env python3
import math
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped


class ReactiveFollowGap(Node):
    def __init__(self):
        super().__init__('reactive_follow_gap')

        self.max_speed = 3.2
        self.max_steering = 0.38
        self.bubble_radius = 0.70
        self.max_range = 8.0
        self.prev_steering = 0.0

        self.drive_pub = self.create_publisher(
            AckermannDriveStamped, '/drive', 10)

        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.lidar_callback, 10)

    def publish_drive(self, steering, speed):
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.drive.steering_angle = float(steering)
        msg.drive.speed = float(speed)
        self.drive_pub.publish(msg)

    def lidar_callback(self, data):
        ranges = np.asarray(data.ranges, dtype=np.float32).copy()
        angles = data.angle_min + np.arange(len(ranges)) * data.angle_increment

        # Invalid readings: infinity means no nearby obstacle
        ranges[np.isinf(ranges)] = self.max_range
        ranges[np.isnan(ranges)] = 0.0
        ranges[ranges < 0.20] = 0.0
        ranges = np.clip(ranges, 0.0, self.max_range)

        # Use forward field of view
        ranges[np.abs(angles) > 1.50] = 0.0

        if not np.any(ranges > 0.20):
            self.publish_drive(0.0, 0.0)
            return

        smooth = np.convolve(ranges, np.ones(5) / 5.0, mode='same')
        smooth[ranges == 0.0] = 0.0

        valid = np.where(smooth > 0.20)[0]
        if valid.size == 0:
            self.publish_drive(0.0, 0.0)
            return

        # Safety bubble around closest obstacle
        closest = valid[np.argmin(smooth[valid])]
        nearest = float(smooth[closest])

        bubble_angle = math.asin(
            min(1.0, self.bubble_radius / max(nearest, 0.20)))
        bubble_size = int(
            bubble_angle / max(abs(data.angle_increment), 1e-6))

        free = smooth.copy()
        left = max(0, closest - bubble_size)
        right = min(len(free), closest + bubble_size + 1)
        free[left:right] = 0.0

        # Find open gaps
        mask = free > 0.30
        edges = np.diff(np.r_[False, mask, False].astype(int))
        starts = np.where(edges == 1)[0]
        ends = np.where(edges == -1)[0]

        if len(starts) == 0:
            self.publish_drive(0.0, 0.0)
            return

        center = len(free) // 2
        gaps = list(zip(starts, ends))

        start, end = max(
            gaps,
            key=lambda g: (g[1] - g[0])
            - 0.25 * abs((g[0] + g[1]) // 2 - center)
        )

        candidates = np.arange(start, end)
        if candidates.size == 0:
            self.publish_drive(0.0, 0.0)
            return

        # Prefer open space near the forward direction
        scores = free[candidates] - 1.2 * np.abs(angles[candidates])
        target = int(candidates[np.argmax(scores)])

        raw_steering = float(angles[target])

        # Smooth steering to reduce sudden changes
        steering = (
            0.55 * self.prev_steering
            + 0.45 * raw_steering
        )

        steering = float(np.clip(
            steering, -self.max_steering, self.max_steering))

        self.prev_steering = steering

        # Measure free distance in the direction of steering
        corridor = np.abs(angles - steering) < 0.20
        ahead = smooth[corridor]
        ahead = ahead[ahead > 0.20]

        if ahead.size == 0:
            self.publish_drive(steering, 0.0)
            return

        clearance = float(np.min(ahead))

        # Obstacle-based speed control
        if clearance < 0.75:
            speed = 0.0
        elif clearance < 1.20:
            speed = 0.8
        elif clearance < 1.80:
            speed = 1.4
        elif clearance < 2.50:
            speed = 2.2
        else:
            speed = self.max_speed

        # Reduce speed for sharp turns
        if abs(steering) > 0.30:
            speed = min(speed, 1.0)
        elif abs(steering) > 0.22:
            speed = min(speed, 1.8)
        elif abs(steering) > 0.14:
            speed = min(speed, 2.6)

        self.publish_drive(steering, speed)


def main(args=None):
    rclpy.init(args=args)
    node = ReactiveFollowGap()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_drive(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
