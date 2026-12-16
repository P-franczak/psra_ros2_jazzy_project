"""Run a controller for one lap and report its deviation from the track STL."""

import argparse
import csv
import json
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
    point_at_progress,
    project_to_path,
    transform_centerline,
)


CONTROLLERS = {
    'wall_pid_controller': 'wall_pid_controller',
    'line_follower_pure_pursuit': 'line_follower_pure_pursuit',
    'line_follower_pure_pursuit_DW': 'line_follower_pure_pursuit_DW',
    'line_follower_stanley': 'line_follower_stanley',
}

CSV_FIELDS = (
    'trial',
    'controller',
    'status',
    'completed_lap',
    'lap_time_s',
    'path_length_m',
    'start_x_m',
    'start_y_m',
    'start_yaw_rad',
    'samples',
    'mae_m',
    'rmse_m',
    'ate_rmse_m',
    'rte_1m_rmse_m',
    'rte_1m_windows',
    'p95_m',
    'max_error_m',
    'progress_m',
    'target_speed_mps',
    'mean_speed_mps',
    'peak_speed_mps',
    'error_sign_reversals',
    'error_variation_per_m',
    'controller_params',
)

TRACE_FIELDS = (
    'trial',
    'controller',
    'target_speed_mps',
    'elapsed_s',
    'x_m',
    'y_m',
    'yaw_rad',
    'actual_speed_mps',
    'path_progress_m',
    'distance_traveled_m',
    'reference_x_m',
    'reference_y_m',
    'ate_reference_x_m',
    'ate_reference_y_m',
    'ate_error_m',
    'signed_error_m',
    'error_sign_reversals',
    'completed_lap',
    'status',
)


def trajectory_error_metrics(samples, rte_interval_m=1.0):
    """Return ATE RMSE and translational RTE RMSE over fixed distance windows."""
    if rte_interval_m <= 0.0 or not math.isfinite(rte_interval_m):
        raise ValueError('RTE interval must be finite and greater than zero')
    if not samples:
        return None, None, 0

    ate_rmse = math.sqrt(statistics.mean(
        sample['ate_error_m'] ** 2 for sample in samples))
    rte_squared_errors = []
    previous = samples[0]
    marker_robot = (previous['x_m'], previous['y_m'])
    marker_reference = (
        previous['ate_reference_x_m'],
        previous['ate_reference_y_m'],
    )
    next_interval = rte_interval_m

    for current in samples[1:]:
        previous_distance = previous['distance_traveled_m']
        current_distance = current['distance_traveled_m']
        segment_distance = current_distance - previous_distance
        if segment_distance > 0.0:
            while next_interval <= current_distance + 1e-9:
                fraction = (
                    (next_interval - previous_distance) / segment_distance)
                fraction = max(0.0, min(1.0, fraction))
                robot_at_interval = tuple(
                    previous[key] + fraction * (current[key] - previous[key])
                    for key in ('x_m', 'y_m')
                )
                reference_at_interval = tuple(
                    previous[key]
                    + fraction * (current[key] - previous[key])
                    for key in ('ate_reference_x_m', 'ate_reference_y_m')
                )
                robot_delta = (
                    robot_at_interval[0] - marker_robot[0],
                    robot_at_interval[1] - marker_robot[1],
                )
                reference_delta = (
                    reference_at_interval[0] - marker_reference[0],
                    reference_at_interval[1] - marker_reference[1],
                )
                rte_squared_errors.append(
                    (robot_delta[0] - reference_delta[0]) ** 2
                    + (robot_delta[1] - reference_delta[1]) ** 2)
                marker_robot = robot_at_interval
                marker_reference = reference_at_interval
                next_interval += rte_interval_m
        previous = current

    rte_rmse = (
        math.sqrt(statistics.mean(rte_squared_errors))
        if rte_squared_errors else None
    )
    return ate_rmse, rte_rmse, len(rte_squared_errors)


class ControllerEvaluator(Node):
    """Collect ground-truth odometry over repeated controller laps."""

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
        self.process = None
        self.results = []
        self.trial_recorded = True
        self.reset_trial_state()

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
        command = [
            'ros2', 'run', 'roboracer_sim',
            CONTROLLERS[self.args.controller],
        ]
        if self.args.controller_params:
            command.append('--ros-args')
            for parameter in self.args.controller_params:
                command.extend(['-p', parameter])
        self.process = subprocess.Popen(command, start_new_session=True)
        self.started_wall_time = time.monotonic()
        self.last_odom_warning = self.started_wall_time
        self.finish_reason = 'running'
        self.get_logger().info(
            f'Uruchomiono regulator: {self.args.controller}, '
            f'próba {self.current_trial}/{self.args.trials}')

    def reset_trial_state(self):
        """Clear measurements before starting another lap trial."""
        self.errors = []
        self.trace_samples = []
        self.speeds = []
        self.done = False
        self.completed_lap = False
        self.finish_reason = 'not started'
        self.started_at = None
        self.started_wall_time = None
        self.last_odom_warning = None
        self.last_pose = None
        self.last_progress = None
        self.start_pose = None
        self.start_path_progress = None
        self.distance_traveled = 0.0
        self.lap_progress = 0.0
        self.lap_time = None

    def start_trial(self, trial_number):
        """Start a trial, continuing from the vehicle's current track pose."""
        self.reset_trial_state()
        self.current_trial = trial_number
        self.trial_recorded = False
        self.start_controller()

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
            self.start_pose = (x, y, self.pose_yaw(msg))
            self.start_path_progress = progress
            self.errors.append(error)
            self.get_logger().info('Rozpoczęto pomiar od bieżącego położenia.')
        else:
            displacement = math.hypot(
                x - self.last_pose[0], y - self.last_pose[1])
            self.distance_traveled += displacement
            delta = (progress - self.last_progress + self.path_length / 2.0)
            delta = delta % self.path_length - self.path_length / 2.0
            self.lap_progress += delta
            self.errors.append(error)

        actual_speed = math.hypot(
            msg.twist.twist.linear.x, msg.twist.twist.linear.y)
        self.speeds.append(actual_speed)
        reference_x, reference_y = point_at_progress(
            progress, self.segments, self.path_length)
        ate_progress = (
            self.start_path_progress + self.distance_traveled
        ) % self.path_length
        ate_reference_x, ate_reference_y = point_at_progress(
            ate_progress, self.segments, self.path_length)
        ate_error = math.hypot(x - ate_reference_x, y - ate_reference_y)
        self.trace_samples.append({
            'trial': self.current_trial,
            'controller': self.args.controller,
            'target_speed_mps': self.target_speed,
            'elapsed_s': stamp - self.started_at,
            'x_m': x,
            'y_m': y,
            'yaw_rad': self.pose_yaw(msg),
            'actual_speed_mps': actual_speed,
            'path_progress_m': progress,
            'distance_traveled_m': self.distance_traveled,
            'reference_x_m': reference_x,
            'reference_y_m': reference_y,
            'ate_reference_x_m': ate_reference_x,
            'ate_reference_y_m': ate_reference_y,
            'ate_error_m': ate_error,
            'signed_error_m': error,
        })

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
        """Print per-trial metrics and aggregate results."""
        print('\n=== Wyniki ewaluacji regulatora ===')
        print(f'Regulator: {self.args.controller}')
        for result in self.results:
            trial = result['trial']
            status = result['status']
            completed_lap = result['completed_lap']
            lap_time = result['lap_time_s']
            samples = result['samples']
            mae = result['mae_m']
            rmse = result['rmse_m']
            p95 = result['p95_m']
            max_error = result['max_error_m']
            mean_speed = result['mean_speed_mps']
            peak_speed = result['peak_speed_mps']
            reversals = result['error_sign_reversals']
            lap_status = 'ukończono' if completed_lap else 'nieukończono'
            print(
                f'Próba {trial}: {status} ({lap_status})')
            if lap_time is not None:
                print(f'  Czas okrążenia: {lap_time:.2f} s')
            if mean_speed is not None and peak_speed is not None:
                print(
                    f'  Prędkość średnia/szczytowa: '
                    f'{mean_speed:.2f}/{peak_speed:.2f} m/s')
            if samples:
                ate = result['ate_rmse_m']
                rte = result['rte_1m_rmse_m']
                ate_text = f'{ate:.3f} m' if ate is not None else 'n/a'
                rte_text = f'{rte:.3f} m' if rte is not None else 'n/a'
                print(
                    f'  MAE: {mae:.3f} m, '
                    f'RMSE: {rmse:.3f} m, '
                    f'ATE: {ate_text}, '
                    f'RTE (1 m): {rte_text}, '
                    f'P95: {p95:.3f} m, '
                    f'maks.: {max_error:.3f} m '
                    f'({samples} próbek)')
                print(
                    f'  Zmiany znaku błędu bocznego: {reversals} '
                    '(diagnostyka oscylacji)')
            else:
                print(f'  Brak próbek z {self.args.odom_topic}.')
        if not self.results:
            print('Nie zarejestrowano żadnej próby.')
            return

        completed = [r for r in self.results if r['completed_lap']]
        print(f'Ukończone okrążenia: {len(completed)}/{len(self.results)}')
        lap_times = [r['lap_time_s'] for r in completed]
        if lap_times:
            print(
                f'Średni czas ukończonego okrążenia: '
                f'{statistics.mean(lap_times):.2f} s')
            if len(lap_times) > 1:
                print(
                    f'Odchylenie standardowe czasu: '
                    f'{statistics.stdev(lap_times):.2f} s')
        rmses = [
            result['rmse_m'] for result in self.results
            if result['rmse_m'] is not None
        ]
        if rmses:
            print(f'Średnie RMSE prób: {statistics.mean(rmses):.3f} m')
        if self.args.csv:
            print(f'Wyniki CSV: {self.args.csv}')

    def record_trial(self):
        """Store this trial's metrics and append them to the optional CSV."""
        if self.trial_recorded:
            return
        absolute_errors = [abs(error) for error in self.errors]
        if absolute_errors:
            rmse = math.sqrt(
                statistics.mean(error ** 2 for error in self.errors))
            percentile_index = math.ceil(0.95 * len(absolute_errors)) - 1
            percentile = sorted(absolute_errors)[percentile_index]
            mae = statistics.mean(absolute_errors)
            maximum = max(absolute_errors)
        else:
            mae = rmse = percentile = maximum = None
        reversals = self.error_sign_reversals(
            self.errors, self.args.error_deadband)
        variation = sum(
            abs(current - previous)
            for previous, current in zip(self.errors, self.errors[1:])
        )
        variation_per_m = (
            variation / self.lap_progress if self.lap_progress > 0.0 else 0.0)
        ate_rmse, rte_rmse, rte_windows = trajectory_error_metrics(
            self.trace_samples)

        result = {
            'trial': self.current_trial,
            'controller': self.args.controller,
            'status': self.finish_reason,
            'completed_lap': self.completed_lap,
            'lap_time_s': self.lap_time,
            'path_length_m': self.path_length,
            'start_x_m': self.start_pose[0] if self.start_pose else None,
            'start_y_m': self.start_pose[1] if self.start_pose else None,
            'start_yaw_rad': self.start_pose[2] if self.start_pose else None,
            'samples': len(self.errors),
            'mae_m': mae,
            'rmse_m': rmse,
            'ate_rmse_m': ate_rmse,
            'rte_1m_rmse_m': rte_rmse,
            'rte_1m_windows': rte_windows,
            'p95_m': percentile,
            'max_error_m': maximum,
            'progress_m': self.lap_progress,
            'target_speed_mps': self.target_speed,
            'mean_speed_mps': (
                statistics.mean(self.speeds) if self.speeds else None),
            'peak_speed_mps': max(self.speeds) if self.speeds else None,
            'error_sign_reversals': reversals,
            'error_variation_per_m': variation_per_m,
            'controller_params': json.dumps(self.args.controller_params),
        }
        self.results.append(result)
        self.trial_recorded = True

        if self.args.csv:
            self.append_csv_result(result)
        if self.args.trace_csv and self.trace_samples:
            self.append_trace_result(result)

    @staticmethod
    def pose_yaw(msg):
        """Return planar yaw from an odometry quaternion."""
        orientation = msg.pose.pose.orientation
        sin_yaw = 2.0 * (
            orientation.w * orientation.z
            + orientation.x * orientation.y
        )
        cos_yaw = 1.0 - 2.0 * (
            orientation.y ** 2 + orientation.z ** 2
        )
        return math.atan2(sin_yaw, cos_yaw)

    def append_csv_result(self, result):
        """Append one completed trial, writing the header for a new file."""
        csv_path = self.args.csv
        csv_path.parent.mkdir(parents=True, exist_ok=True)
        write_header = not csv_path.exists() or csv_path.stat().st_size == 0
        if not write_header:
            with csv_path.open(encoding='utf-8', newline='') as csv_file:
                existing_fields = next(csv.reader(csv_file), [])
            if tuple(existing_fields) != CSV_FIELDS:
                raise ValueError(
                    f'{csv_path} uses a different CSV schema; choose a new '
                    'summary file for this evaluator version')
        with csv_path.open('a', encoding='utf-8', newline='') as csv_file:
            writer = csv.DictWriter(csv_file, fieldnames=CSV_FIELDS)
            if write_header:
                writer.writeheader()
            writer.writerow(result)

    def append_trace_result(self, result):
        """Append all samples from the completed or interrupted trial."""
        trace_path = self.args.trace_csv
        trace_path.parent.mkdir(parents=True, exist_ok=True)
        write_header = (
            not trace_path.exists() or trace_path.stat().st_size == 0)
        if not write_header:
            with trace_path.open(encoding='utf-8', newline='') as csv_file:
                existing_fields = next(csv.reader(csv_file), [])
            if tuple(existing_fields) != TRACE_FIELDS:
                raise ValueError(
                    f'{trace_path} uses a different CSV schema; choose a '
                    'new telemetry file for this evaluator version')
        with trace_path.open('a', encoding='utf-8', newline='') as csv_file:
            writer = csv.DictWriter(csv_file, fieldnames=TRACE_FIELDS)
            if write_header:
                writer.writeheader()
            for sample in self.trace_samples:
                writer.writerow({
                    **sample,
                    'error_sign_reversals': result['error_sign_reversals'],
                    'completed_lap': self.completed_lap,
                    'status': self.finish_reason,
                })

    @staticmethod
    def error_sign_reversals(errors, deadband):
        """Count meaningful signed-error direction changes."""
        previous_sign = 0
        reversals = 0
        for error in errors:
            if error > deadband:
                current_sign = 1
            elif error < -deadband:
                current_sign = -1
            else:
                continue
            if previous_sign and current_sign != previous_sign:
                reversals += 1
            previous_sign = current_sign
        return reversals

    @property
    def target_speed(self):
        """Return the requested cruise speed, if it was supplied."""
        if self.args.target_speed is not None:
            return self.args.target_speed
        for parameter in self.args.controller_params:
            name, separator, value = parameter.partition(':=')
            if separator and name.strip() == 'speed':
                try:
                    return float(value)
                except ValueError:
                    return None
        return None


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
    parser.add_argument(
        '--trials', type=int, default=1,
        help='number of consecutive one-lap trials (default: 1)')
    parser.add_argument(
        '--csv', type=Path,
        help='append per-trial results to this CSV file')
    parser.add_argument(
        '--trace-csv', type=Path,
        help='append per-odometry-sample telemetry to this CSV file')
    parser.add_argument(
        '--target-speed', type=float,
        help='requested cruise speed in m/s (also inferred from speed:=...)')
    parser.add_argument(
        '--error-deadband', type=float, default=0.02,
        help='ignore signed-error changes within this band (default: 0.02 m)')
    parser.add_argument(
        '--controller-param', dest='controller_params', action='append',
        default=[], metavar='NAME:=VALUE',
        help='set a ROS parameter on the controller; may be repeated')
    parsed, ros_args = parser.parse_known_args(argv)
    if parsed.max_runtime <= 0.0:
        parser.error('--max-runtime must be greater than zero')
    if parsed.trials <= 0:
        parser.error('--trials must be greater than zero')
    if parsed.target_speed is not None and parsed.target_speed <= 0.0:
        parser.error('--target-speed must be greater than zero')
    if not math.isfinite(parsed.error_deadband) or parsed.error_deadband < 0.0:
        parser.error('--error-deadband must be finite and non-negative')
    for parameter in parsed.controller_params:
        name, separator, value = parameter.partition(':=')
        if not separator or not name or not value:
            parser.error(
                '--controller-param must use the form NAME:=VALUE')
    return parsed, ros_args


def main(args=None):
    """Run the evaluator until one lap ends or an exit condition occurs."""
    cli_args = sys.argv[1:] if args is None else args
    evaluator_args, ros_args = parse_args(cli_args)
    rclpy.init(args=ros_args)
    evaluator = ControllerEvaluator(evaluator_args)
    try:
        for trial_number in range(1, evaluator_args.trials + 1):
            if not rclpy.ok():
                break
            evaluator.start_trial(trial_number)
            while rclpy.ok() and not evaluator.done:
                rclpy.spin_once(evaluator, timeout_sec=0.2)
            if not rclpy.ok() and not evaluator.done:
                evaluator.finish_reason = 'ROS shutdown'
                evaluator.done = True
            evaluator.stop_controller()
            evaluator.record_trial()
    except KeyboardInterrupt:
        evaluator.finish_reason = 'interrupted by user'
        evaluator.done = True
    finally:
        evaluator.stop_controller()
        if not evaluator.trial_recorded:
            if evaluator.finish_reason == 'running':
                evaluator.finish_reason = 'evaluation aborted'
            evaluator.record_trial()
        evaluator.print_summary()
        evaluator.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
