#!/usr/bin/env python3

import csv
import math
import os
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped


class PIDController(Node):

    def __init__(self):
        super().__init__('pid_controller_node')

        self.declare_parameter(
            'path_file',
            os.path.abspath(
                os.path.join(
                    os.path.dirname(__file__),
                    '../../waypoints/Catalunya_full_track.csv'
                )
            )
        )
        self.declare_parameter('lookahead', 1.0)
        self.declare_parameter('wheelbase', 0.3302)
        self.declare_parameter('target_speed', 0.5)
        self.declare_parameter('max_speed', 0.5)
        self.declare_parameter('max_steering', 0.4189)
        self.declare_parameter('kp', 0.25)
        self.declare_parameter('ki', 0.02)
        self.declare_parameter('kd', 0.005)

        self.lookahead = float(self.get_parameter('lookahead').value)
        self.wheelbase = float(self.get_parameter('wheelbase').value)
        self.target_speed = float(self.get_parameter('target_speed').value)
        self.max_speed = float(self.get_parameter('max_speed').value)
        self.max_steering = float(self.get_parameter('max_steering').value)

        self.kp = float(self.get_parameter('kp').value)
        self.ki = float(self.get_parameter('ki').value)
        self.kd = float(self.get_parameter('kd').value)

        path_file = self.get_parameter('path_file').value
        self.path = []

        with open(path_file, 'r') as file:
            reader = csv.DictReader(file)
            for row in reader:
                self.path.append((
                    float(row['x']),
                    float(row['y'])
                ))

        if len(self.path) < 2:
            raise RuntimeError('Global path must contain at least 2 points')

        self.path_length = len(self.path)
        self.last_index = 0

        self.x = None
        self.y = None
        self.yaw = None
        self.current_speed = 0.0

        self.integral = 0.0
        self.previous_error = None
        self.previous_time = time.monotonic()
        self.previous_steering = 0.0

        self.odom_sub = self.create_subscription(
            Odometry,
            '/ego_racecar/odom',
            self.odom_callback,
            10
        )

        self.drive_pub = self.create_publisher(
            AckermannDriveStamped, '/drive', 10
        )

        self.opp_pub = self.create_publisher(
            AckermannDriveStamped, '/opp_drive', 10
        )

        self.timer = self.create_timer(0.02, self.control_loop)

        self.get_logger().info(
            f'Loaded {self.path_length} global path waypoints'
        )
        self.get_logger().info(
            'Sequential path tracking + Pure Pursuit + PID initialized'
        )

    def odom_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation
        sin_yaw = 2.0 * (q.w * q.z + q.x * q.y)
        cos_yaw = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.yaw = math.atan2(sin_yaw, cos_yaw)

        self.current_speed = msg.twist.twist.linear.x

    def publish_drive(self, speed, steering):
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.drive.speed = float(speed)
        msg.drive.steering_angle = float(steering)
        self.drive_pub.publish(msg)

    def find_target(self):
        # Search only forward from the previous waypoint.
        search_count = min(40, self.path_length)
        best_index = self.last_index
        best_distance = float('inf')

        for step in range(search_count):
            index = (self.last_index + step) % self.path_length
            px, py = self.path[index]
            distance = math.hypot(px - self.x, py - self.y)

            if distance < best_distance:
                best_distance = distance
                best_index = index

        self.last_index = best_index

        # Stop if the car is too far from the planned path.
        if best_distance > 1.5:
            return None, best_distance

        # Move forward along the path by lookahead distance.
        travelled = 0.0
        index = best_index

        for _ in range(self.path_length):
            next_index = (index + 1) % self.path_length

            x1, y1 = self.path[index]
            x2, y2 = self.path[next_index]

            travelled += math.hypot(x2 - x1, y2 - y1)
            index = next_index

            if travelled >= self.lookahead:
                return self.path[index], best_distance

        return self.path[(best_index + 1) % self.path_length], best_distance

    def pure_pursuit(self, target_x, target_y):
        dx = target_x - self.x
        dy = target_y - self.y

        local_x = (
            math.cos(self.yaw) * dx +
            math.sin(self.yaw) * dy
        )
        local_y = (
            -math.sin(self.yaw) * dx +
            math.cos(self.yaw) * dy
        )

        distance_sq = local_x**2 + local_y**2

        if local_x <= 0.0 or distance_sq < 0.001:
            return None

        curvature = 2.0 * local_y / distance_sq
        steering = math.atan(self.wheelbase * curvature)

        steering = max(
            -self.max_steering,
            min(self.max_steering, steering)
        )

        steering = (
            0.7 * self.previous_steering +
            0.3 * steering
        )

        self.previous_steering = steering
        return steering

    def pid_speed(self):
        now = time.monotonic()
        dt = max(0.001, min(now - self.previous_time, 0.1))

        error = self.target_speed - self.current_speed
        self.integral += error * dt
        self.integral = max(-2.0, min(2.0, self.integral))

        derivative = 0.0
        if self.previous_error is not None:
            derivative = (error - self.previous_error) / dt

        output = (
            self.target_speed +
            self.kp * error +
            self.ki * self.integral +
            self.kd * derivative
        )

        self.previous_error = error
        self.previous_time = now

        return max(0.0, min(self.max_speed, output))

    def control_loop(self):
        opp_msg = AckermannDriveStamped()
        opp_msg.header.stamp = self.get_clock().now().to_msg()
        opp_msg.drive.speed = 0.0
        opp_msg.drive.steering_angle = 0.0
        self.opp_pub.publish(opp_msg)

        if self.x is None or self.y is None or self.yaw is None:
            return

        target, path_error = self.find_target()

        if target is None:
            self.publish_drive(0.0, 0.0)
            self.get_logger().warn(
                f'Car lost path: distance={path_error:.2f} m. Stopping.',
                throttle_duration_sec=2.0
            )
            return

        target_x, target_y = target
        steering = self.pure_pursuit(target_x, target_y)

        if steering is None:
            self.publish_drive(0.0, 0.0)
            self.get_logger().warn(
                'Target is behind the car. Stopping for safety.',
                throttle_duration_sec=2.0
            )
            return

        speed = self.pid_speed()
        self.publish_drive(speed, steering)

    def destroy_node(self):
        self.get_logger().info('PID controller stopped')
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PIDController()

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
