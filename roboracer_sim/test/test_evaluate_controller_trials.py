"""Tests for the controller evaluator's command-line options."""

import math

import pytest

from roboracer_sim.evaluate_controller_trials import (
    CONTROLLERS,
    ControllerEvaluator,
    parse_args,
    trajectory_error_metrics,
)


def test_parse_args_supports_stanley_trials_csv_and_parameters(tmp_path):
    """Expose the Stanley controller and benchmark options."""
    csv_path = tmp_path / 'results.csv'
    args, ros_args = parse_args([
        '--controller', 'line_follower_stanley',
        '--trials', '3',
        '--csv', str(csv_path),
        '--controller-param', 'speed:=0.8',
        '--controller-param', 'k:=1.2',
    ])

    assert args.controller in CONTROLLERS
    assert args.trials == 3
    assert args.csv == csv_path
    assert args.controller_params == ['speed:=0.8', 'k:=1.2']
    assert ros_args == []


def test_parse_args_supports_telemetry_and_target_speed(tmp_path):
    """Expose requested and measured speed telemetry options."""
    args, ros_args = parse_args([
        '--controller', 'line_follower_pure_pursuit_DW',
        '--target-speed', '1.2',
        '--trace-csv', str(tmp_path / 'trace.csv'),
    ])

    assert args.controller == 'line_follower_pure_pursuit_DW'
    assert args.target_speed == 1.2
    assert args.trace_csv == tmp_path / 'trace.csv'
    assert args.error_deadband == 0.02
    assert ros_args == []


def test_error_sign_reversals_ignores_deadband_noise():
    """Count lateral error reversals without counting small values."""
    assert ControllerEvaluator.error_sign_reversals(
        [0.03, 0.01, -0.01, -0.04, 0.03], 0.02) == 2


def test_trajectory_metrics_compute_ate_and_one_meter_rte():
    """ATE measures absolute path distance; RTE compares 1 m motion windows."""
    samples = [
        {
            'distance_traveled_m': 0.0,
            'x_m': 0.0,
            'y_m': 0.0,
            'ate_reference_x_m': 0.0,
            'ate_reference_y_m': 0.0,
            'ate_error_m': 0.0,
        },
        {
            'distance_traveled_m': 0.5,
            'x_m': 0.5,
            'y_m': 0.1,
            'ate_reference_x_m': 0.5,
            'ate_reference_y_m': 0.0,
            'ate_error_m': 0.1,
        },
        {
            'distance_traveled_m': 1.5,
            'x_m': 1.5,
            'y_m': 0.2,
            'ate_reference_x_m': 1.5,
            'ate_reference_y_m': 0.0,
            'ate_error_m': 0.2,
        },
    ]

    ate, rte, windows = trajectory_error_metrics(samples)

    assert ate == pytest.approx(math.sqrt((0.0 + 0.01 + 0.04) / 3.0))
    assert rte == pytest.approx(0.15)
    assert windows == 1


def test_parse_args_preserves_ros_arguments():
    """Leave ROS-specific arguments for rclpy initialization."""
    args, ros_args = parse_args([
        '--controller', 'wall_pid_controller',
        '--ros-args', '--log-level', 'warn',
    ])

    assert args.controller == 'wall_pid_controller'
    assert ros_args == ['--ros-args', '--log-level', 'warn']
