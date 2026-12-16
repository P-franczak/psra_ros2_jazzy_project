"""Run a controller for one lap and report its deviation from the track STL."""

import argparse
import math
import os
import signal
import statistics
import subprocess
import sys
import time
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from geometry_msgs.msg import Twist

from nav_msgs.msg import Odometry

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from roboracer_sim.track_metrics import (
    build_segments,
    load_centerline,
    project_to_path,
    transform_centerline,
)


CONTROLLERS = {
    'wall_pid_controller': 'wall_pid_controller',
    'line_follower_pure_pursuit': 'line_follower_pure_pursuit',
    'line_follower_pure_pursuit_DW': 'line_follower_pure_pursuit_DW',
    'line_follower_stanley': 'line_follower_stanley',
}


class ControllerEvaluator(Node):
    """Collect ground-truth odometry while a selected controller drives."""

    def __init__(self, args):
        """Load the centerline and initialize ROS interfaces."""
        super().__init__('controller_evaluator')
        self.args = args
        track_file = args.track_file or (
            Path(get_package_share_directory('roboracer_sim'))
            / 'meshes' / 'centerline.stl'
        )
        centerline = transform_centerline(
            load_centerline(track_file),
            args.track_x,
            args.track_y,
            math.radians(args.track_yaw),
        )
        self.segments, self.path_length = build_segments(centerline)
        self.errors = []
        self.process = None
        self.done = False
        self.completed_lap = False
        self.finish_reason = 'not started'
        self.started_at = None
        self.started_wall_time = None
        self.last_odom_warning = None
        self.last_pose = None
        self.last_progress = None
        self.lap_progress = 0.0
        self.lap_time = None

        self.create_subscription(
            Odometry,
            args.odom_topic,
            self.odom_callback,
            qos_profile_sensor_data,
        )
        self.cmd_pub = self.create_publisher(Twist, args.cmd_topic, 10)
        self.create_timer(0.1, self.watch_controller)
        self.get_logger().info(
            f'Referencja: {track_file} ({self.path_length:.2f} m), '
            f'odometria: {args.odom_topic}')

    def start_controller(self):
        """Start the selected ROS executable as a child process."""
        self.process = subprocess.Popen([
            'ros2', 'run', 'roboracer_sim', CONTROLLERS[self.args.controller],
        ], start_new_session=True)
        self.started_wall_time = time.monotonic()
        self.last_odom_warning = self.started_wall_time
        self.finish_reason = 'running'
        self.get_logger().info(
            f'Uruchomiono regulator: {self.args.controller}')

    def odom_callback(self, msg):
        """Update lap progress and signed ground-truth lateral deviation."""
        if self.done:
            return
        position = msg.pose.pose.position
        x, y = position.x, position.y
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        predicted_progress = None
        if self.last_pose is not None:
            displacement = math.hypot(
                x - self.last_pose[0], y - self.last_pose[1])
            predicted_progress = (
                self.last_progress + displacement
            ) % self.path_length

        progress, error = project_to_path(
            x, y, self.segments, self.path_length, predicted_progress)

        if self.started_at is None:
            self.started_at = stamp
            self.errors.append(error)
            self.get_logger().info('Rozpoczęto pomiar od bieżącego położenia.')
        else:
            delta = (progress - self.last_progress + self.path_length / 2.0)
            delta = delta % self.path_length - self.path_length / 2.0
            self.lap_progress += delta
            self.errors.append(error)

        self.last_pose = (x, y)
        self.last_progress = progress

        if self.lap_progress >= self.path_length:
            self.completed_lap = True
            self.done = True
            self.finish_reason = 'one lap completed'
            self.lap_time = stamp - self.started_at
            self.get_logger().info('Ukończono jedno okrążenie.')

    def watch_controller(self):
        """Stop evaluation if the child exits or the time limit is reached."""
        if self.done or self.process is None:
            return
        return_code = self.process.poll()
        if return_code is not None:
            self.done = True
            self.finish_reason = (
                f'controller exited with code {return_code}')
            self.get_logger().error(self.finish_reason)
        elif (time.monotonic() - self.started_wall_time
              > self.args.max_runtime):
            self.done = True
            if self.started_at is None:
                self.finish_reason = (
                    f'no odometry received on {self.args.odom_topic} '
                    f'within {self.args.max_runtime:.0f} seconds')
            else:
                self.finish_reason = (
                    'maximum runtime reached before lap completion')
            self.get_logger().error(self.finish_reason)
        elif (self.started_at is None
              and time.monotonic() - self.last_odom_warning >= 5.0):
            self.last_odom_warning = time.monotonic()
            self.get_logger().warning(
                f'Brak danych na {self.args.odom_topic}; sprawdź bridge, '
                'ROS_DOMAIN_ID i dostępność topicu.')

    def stop_controller(self):
        """Publish stop commands, then terminate the controller process."""
        stop = Twist()
        for _ in range(5):
            if self.context.ok():
                self.cmd_pub.publish(stop)
                time.sleep(0.05)

        if self.process is not None and self.process.poll() is None:
            try:
                os.killpg(self.process.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                self.process.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(self.process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                self.process.wait()

    def print_summary(self):
        """Print and save lap status, duration, and trajectory statistics."""
        lines = [
            '=== Wynik ewaluacji regulatora ===',
            f'Regulator: {self.args.controller}',
            f'Status: {self.finish_reason}',
        ]
        if self.completed_lap:
            lines.extend((
                f'Czas okrążenia: {self.lap_time:.2f} s',
                f'Długość referencyjna: {self.path_length:.2f} m',
            ))
        if self.errors:
            absolute_errors = [abs(error) for error in self.errors]
            rmse = math.sqrt(
                statistics.mean(error ** 2 for error in self.errors))
            percentile_index = math.ceil(0.95 * len(absolute_errors)) - 1
            percentile = sorted(absolute_errors)[percentile_index]
            lines.extend((
                f'Próbki ground truth: {len(self.errors)}',
                f'Błąd średni bezwzględny: '
                f'{statistics.mean(absolute_errors):.3f} m',
                f'RMSE odchyłki od centerline: {rmse:.3f} m',
                f'95. percentyl błędu: {percentile:.3f} m',
                f'Maksymalna odchyłka: {max(absolute_errors):.3f} m',
            ))
            if not self.completed_lap:
                lines.append(
                    f'Przejechany postęp: {self.lap_progress:.2f} m')
        else:
            lines.append(
                f'Brak próbek z {self.args.odom_topic}; nie obliczono '
                'błędu trajektorii. Sprawdź topic odometrii, QoS oraz '
                'ROS_DOMAIN_ID.')

        summary = '\n'.join(lines)
        results_dir = Path.cwd() / 'src/controllers_results'
        results_dir.mkdir(parents=True, exist_ok=True)
        results_file = (
            results_dir / f'{self.args.controller}_results.txt')
        results_file.write_text(summary + '\n', encoding='utf-8')
        print(f'\n{summary}')
        print(f'Zapisano wynik: {results_file}')


def parse_args(argv):
    """Parse evaluator options while leaving ROS arguments for rclpy."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--controller', choices=CONTROLLERS, required=True)
    parser.add_argument('--track-file', type=Path)
    parser.add_argument('--track-x', type=float, default=0.7)
    parser.add_argument('--track-y', type=float, default=-2.0)
    parser.add_argument('--track-yaw', type=float, default=0.0)
    parser.add_argument('--odom-topic', default='/odom')
    parser.add_argument('--cmd-topic', default='/cmd_vel')
    parser.add_argument('--max-runtime', type=float, default=300.0)
    parsed, ros_args = parser.parse_known_args(argv)
    if parsed.max_runtime <= 0.0:
        parser.error('--max-runtime must be greater than zero')
    return parsed, ros_args


def main(args=None):
    """Run the evaluator until one lap ends or an exit condition occurs."""
    cli_args = sys.argv[1:] if args is None else args
    evaluator_args, ros_args = parse_args(cli_args)
    rclpy.init(args=ros_args)
    evaluator = ControllerEvaluator(evaluator_args)
    try:
        evaluator.start_controller()
        while rclpy.ok() and not evaluator.done:
            rclpy.spin_once(evaluator, timeout_sec=0.2)
    except KeyboardInterrupt:
        evaluator.finish_reason = 'interrupted by user'
    finally:
        evaluator.stop_controller()
        evaluator.print_summary()
        evaluator.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
