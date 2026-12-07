#!/usr/bin/env python3
import math
import os
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool


class LapTimer(Node):
    def __init__(self):
        super().__init__('lap_timer')

        self.declare_parameter('target_laps', 10)
        self.declare_parameter('finish_radius', 2.5)
        self.declare_parameter('minimum_lap_distance', 150.0)
        self.declare_parameter('max_lap_time', 180.0)
        self.declare_parameter('time_scale', 1.0)
        self.declare_parameter(
            'results_file',
            '/home/khan/F1Tenth-Repository/final_exam/lap_results.txt'
        )

        self.target_laps = int(self.get_parameter('target_laps').value)
        self.finish_radius = float(self.get_parameter('finish_radius').value)
        self.minimum_lap_distance = float(self.get_parameter('minimum_lap_distance').value)
        self.max_lap_time = float(self.get_parameter('max_lap_time').value)
        self.time_scale = float(self.get_parameter('time_scale').value)
        self.results_file = str(self.get_parameter('results_file').value)

        self.odom_sub = self.create_subscription(
            Odometry,
            '/ego_racecar/odom',
            self.odom_callback,
            10
        )

        self.collision_sub = self.create_subscription(
            Bool,
            '/ego_collision',
            self.collision_callback,
            10
        )

        self.start_position = None
        self.last_position = None
        self.last_crossing = None
        self.path_distance = 0.0

        self.lap_count = 0
        self.lap_times = []
        self.fastest_lap = None

        self.armed = True
        self.collision_active = False
        self.success_reported = False

        self.get_logger().info(
            f'Lap timer started (target={self.target_laps} clean laps, '
            f'max_lap_time={self.max_lap_time:.1f}s).'
        )

    def reset_tracking(self):
        self.start_position = None
        self.last_position = None
        self.last_crossing = None
        self.path_distance = 0.0
        self.armed = True

    def collision_callback(self, msg):
        if msg.data and not self.collision_active:
            self.collision_active = True

            self.lap_count = 0
            self.lap_times = []
            self.fastest_lap = None
            self.success_reported = False
            self.reset_tracking()

            self.get_logger().error(
                'COLLISION DETECTED! Attempt invalid. '
                'Clean lap count reset to 0.'
            )

        elif not msg.data and self.collision_active:
            self.collision_active = False
            self.reset_tracking()

            self.get_logger().info(
                'Collision status cleared. Ready for a new attempt.'
            )

    def _write_results(self):
        try:
            parent = os.path.dirname(self.results_file)
            if parent:
                os.makedirs(parent, exist_ok=True)
            avg_lap = sum(self.lap_times) / len(self.lap_times)
            with open(self.results_file, 'w') as f:
                f.write('F1TENTH Catalunya 2-Car Final Exam Results\n')
                f.write(f'Clean Laps: {self.lap_count}/{self.target_laps}\n')
                f.write(f'Fastest Lap: {self.fastest_lap:.2f} s\n')
                f.write(f'Average Lap: {avg_lap:.2f} s\n')
                for idx, lt in enumerate(self.lap_times, 1):
                    f.write(f'Lap {idx}: {lt:.2f} s\n')
        except Exception as exc:
            self.get_logger().warning(f'Could not write results file: {exc}')

    def odom_callback(self, msg):
        if self.collision_active or self.success_reported:
            return

        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        now = time.monotonic()

        if self.start_position is None:
            self.start_position = (x, y)
            self.last_position = (x, y)
            self.last_crossing = now

            self.get_logger().info(
                f'Start point recorded: x={x:.2f}, y={y:.2f}'
            )
            return

        dx = x - self.last_position[0]
        dy = y - self.last_position[1]

        self.path_distance += math.hypot(dx, dy)
        self.last_position = (x, y)

        distance_to_start = math.hypot(
            x - self.start_position[0],
            y - self.start_position[1]
        )

        if not self.armed and distance_to_start > 5.0:
            self.armed = True

        if (
            self.armed
            and self.path_distance >= self.minimum_lap_distance
            and distance_to_start <= self.finish_radius
        ):
            real_lap_time = now - self.last_crossing
            lap_time = real_lap_time * self.time_scale

            if lap_time >= self.max_lap_time:
                self.lap_count = 0
                self.lap_times = []
                self.fastest_lap = None
                self.success_reported = False
                self.get_logger().warning(
                    f'LAP TOO SLOW: {lap_time:.2f}s (limit: '
                    f'{self.max_lap_time:.2f}s). Consecutive lap count reset.'
                )
            else:
                self.lap_count += 1
                self.lap_times.append(lap_time)

                if self.fastest_lap is None or lap_time < self.fastest_lap:
                    self.fastest_lap = lap_time

                if abs(self.time_scale - 1.0) > 0.05:
                    self.get_logger().info(
                        f'CLEAN LAP {self.lap_count}/{self.target_laps} | '
                        f'Sim Time: {lap_time:.2f} s '
                        f'(Real: {real_lap_time:.2f} s @ {self.time_scale:.1f}x) | '
                        f'Fastest: {self.fastest_lap:.2f} s'
                    )
                else:
                    self.get_logger().info(
                        f'CLEAN LAP {self.lap_count}/{self.target_laps} | '
                        f'Time: {lap_time:.2f} seconds | '
                        f'Fastest: {self.fastest_lap:.2f} seconds'
                    )

            self.last_crossing = now
            self.path_distance = 0.0
            self.armed = False

            if self.lap_count >= self.target_laps:
                self.success_reported = True
                self._write_results()
                self.get_logger().info(
                    f'SUCCESS: {self.target_laps} consecutive laps completed '
                    'without a detected collision! '
                    f'Fastest lap: {self.fastest_lap:.2f} seconds.'
                )


def main(args=None):
    rclpy.init(args=args)
    node = LapTimer()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
