#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry


class TwoRobotController(Node):

    def __init__(self):
        super().__init__('two_robot_controller')

        # Robot 1 command publisher
        self.robot1_pub = self.create_publisher(
            AckermannDriveStamped,
            '/drive',
            10
        )

        # Robot 2 command publisher
        self.robot2_pub = self.create_publisher(
            AckermannDriveStamped,
            '/opp_drive',
            10
        )

        # Robot 1 odometry subscriber
        self.robot1_odom_sub = self.create_subscription(
            Odometry,
            '/ego_racecar/odom',
            self.robot1_odom_callback,
            10
        )

        # Robot 2 odometry subscriber
        self.robot2_odom_sub = self.create_subscription(
            Odometry,
            '/opp_racecar/odom',
            self.robot2_odom_callback,
            10
        )

        # Record when the program starts
        self.start_time = self.get_clock().now()

        # Store the latest odometry
        self.robot1_position = None
        self.robot2_position = None

        # Print status approximately once per second
        self.last_status_time = -1

        # Publish commands at 10 Hz
        self.timer = self.create_timer(
            0.1,
            self.control_callback
        )

        self.get_logger().info(
            'Two-robot controller started.'
        )

        self.get_logger().info(
            'Robot 1 command topic: /drive'
        )

        self.get_logger().info(
            'Robot 2 command topic: /opp_drive'
        )

    def create_drive_message(self, speed, steering_angle):

        msg = AckermannDriveStamped()

        msg.header.stamp = self.get_clock().now().to_msg()

        msg.drive.speed = float(speed)
        msg.drive.steering_angle = float(steering_angle)

        return msg

    def robot1_odom_callback(self, msg):

        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        self.robot1_position = (x, y)

    def robot2_odom_callback(self, msg):

        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        self.robot2_position = (x, y)

    def get_robot1_command(self, elapsed):

        # Phase 1: Move forward for 3 seconds
        if elapsed < 3.0:
            return 0.5, 0.0

        # Phase 2: Turn for 2 seconds
        elif elapsed < 5.0:
            return 0.3, 0.3

        # Phase 3: Stop
        else:
            return 0.0, 0.0

    def get_robot2_command(self, elapsed):

        # Phase 1: Stay stopped for 3 seconds
        if elapsed < 3.0:
            return 0.0, 0.0

        # Phase 2: Move forward for 2 seconds
        elif elapsed < 5.0:
            return 0.5, 0.0

        # Phase 3: Turn in the opposite direction
        elif elapsed < 7.0:
            return 0.3, -0.3

        # Phase 4: Stop
        else:
            return 0.0, 0.0

    def control_callback(self):

        elapsed = (
            self.get_clock().now() - self.start_time
        ).nanoseconds / 1e9

        # Calculate Robot 1 command
        speed1, steering1 = self.get_robot1_command(
            elapsed
        )

        # Calculate Robot 2 command
        speed2, steering2 = self.get_robot2_command(
            elapsed
        )

        # Publish Robot 1 command
        msg1 = self.create_drive_message(
            speed1,
            steering1
        )

        self.robot1_pub.publish(msg1)

        # Publish Robot 2 command
        msg2 = self.create_drive_message(
            speed2,
            steering2
        )

        self.robot2_pub.publish(msg2)

        # Print status approximately once per second
        current_second = int(elapsed)

        if current_second != self.last_status_time:

            self.last_status_time = current_second

            self.get_logger().info(
                f'Time: {elapsed:.1f}s | '
                f'Robot 1: speed={speed1:.2f}, '
                f'steering={steering1:.2f} | '
                f'Robot 2: speed={speed2:.2f}, '
                f'steering={steering2:.2f}'
            )

            if self.robot1_position is not None:

                x1, y1 = self.robot1_position

                self.get_logger().info(
                    f'Robot 1 odometry: '
                    f'x={x1:.3f}, y={y1:.3f}'
                )

            if self.robot2_position is not None:

                x2, y2 = self.robot2_position

                self.get_logger().info(
                    f'Robot 2 odometry: '
                    f'x={x2:.3f}, y={y2:.3f}'
                )

    def stop_robots(self):

        self.get_logger().info(
            'Stopping both robots...'
        )

        # Send zero-speed commands repeatedly to both topics
        stop_msg1 = self.create_drive_message(0.0, 0.0)
        stop_msg2 = self.create_drive_message(0.0, 0.0)

        for _ in range(10):

            self.robot1_pub.publish(stop_msg1)
            self.robot2_pub.publish(stop_msg2)

            # Allow time for the messages to be transmitted
            import time
            time.sleep(0.05)

        self.get_logger().info(
            'Zero-speed commands sent to both robots.'
        )


def main(args=None):

    rclpy.init(args=args)

    node = TwoRobotController()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        # Send stop commands before shutting ROS down
        node.stop_robots()

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
