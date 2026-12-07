#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import csv
import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry


class WaypointsLogger(Node):
    def __init__(self):
        super().__init__('waypoints_logger')

        self.filename = os.path.expanduser(
            '~/F1Tenth-Repository/src/waypoints/catalunya_path.csv'
        )

        self.odom_topic = '/ego_racecar/odom'
        self.min_distance = 0.15
        self.last_position = None
        self.waypoints = []

        self.create_subscription(
            Odometry,
            self.odom_topic,
            self.save_waypoint,
            10
        )

        self.get_logger().info(
            'Catalunya waypoint recorder started. Waiting for odometry...'
        )

    def has_moved_significantly(self, x, y):
        if self.last_position is None:
            return True

        dx = x - self.last_position[0]
        dy = y - self.last_position[1]

        return math.sqrt(dx * dx + dy * dy) >= self.min_distance

    def save_waypoint(self, data):
        x = data.pose.pose.position.x
        y = data.pose.pose.position.y

        q = data.pose.pose.orientation

        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

        if self.has_moved_significantly(x, y):
            self.waypoints.append([x, y, yaw])
            self.last_position = (x, y)

            if len(self.waypoints) % 100 == 0:
                self.get_logger().info(
                    f'Waypoints recorded: {len(self.waypoints)}'
                )

    def save_to_file(self):
        if not self.waypoints:
            self.get_logger().warning('No waypoints recorded. CSV not created.')
            return

        os.makedirs(os.path.dirname(self.filename), exist_ok=True)

        with open(self.filename, 'w', newline='') as file:
            writer = csv.writer(file)
            writer.writerow(['x', 'y', 'w'])
            writer.writerows(self.waypoints)

        self.get_logger().info(
            f'Saved {len(self.waypoints)} waypoints to {self.filename}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = WaypointsLogger()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save_to_file()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
