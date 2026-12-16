"""Find a controller's highest repeatable speed within tracking limits."""

import argparse
import csv
import math
import subprocess
from datetime import datetime
from decimal import Decimal
from pathlib import Path

from roboracer_sim.evaluate_controller_trials import CONTROLLERS


SWEEP_FIELDS = (
    'controller',
    'target_speed_mps',
    'trials_requested',
    'completed_laps',
    'passing_trials',
    'mean_peak_speed_mps',
    'mean_p95_error_m',
    'worst_p95_error_m',
    'mean_ate_rmse_m',
    'mean_rte_1m_rmse_m',
    'mean_error_sign_reversals',
    'mean_error_variation_per_m',
    'max_error_limit_m',
    'passed',
    'stop_reason',
)

TRIAL_FIELDS = (
    'completed_lap',
    'p95_m',
    'ate_rmse_m',
    'rte_1m_rmse_m',
    'max_error_m',
    'peak_speed_mps',
    'error_sign_reversals',
    'error_variation_per_m',
)


def build_speeds(start, maximum, step):
    """Return an inclusive ascending Decimal speed sequence."""
    if not all(value.is_finite() for value in (start, maximum, step)):
        raise ValueError('speed values must be finite numbers')
    if start <= 0 or maximum < start or step <= 0:
        raise ValueError(
            'speeds must satisfy 0 < start <= maximum and step > 0')
    speeds = []
    current = start
    while current <= maximum:
        speeds.append(current)
        current += step
    return speeds


def summarize_trials(rows, trials, max_error_limit):
    """Determine whether every requested trial met the tracking criteria."""
    completed = []
    passing = []
    p95_values = []
    ate_values = []
    rte_values = []
    peak_speeds = []
    reversals = []
    variations = []

    for row in rows:
        is_completed = row['completed_lap'].strip().lower() in (
            'true', '1', 'yes')
        if not is_completed:
            continue
        completed.append(row)
        try:
            maximum = float(row['max_error_m'])
        except (TypeError, ValueError):
            continue
        if not math.isfinite(maximum) or maximum < 0.0:
            continue
        try:
            p95 = float(row['p95_m'])
        except (TypeError, ValueError):
            p95 = math.nan
        if math.isfinite(p95) and p95 >= 0.0:
            p95_values.append(p95)
        for field, values in (
                ('ate_rmse_m', ate_values),
                ('rte_1m_rmse_m', rte_values)):
            try:
                metric = float(row[field])
            except (TypeError, ValueError):
                continue
            if math.isfinite(metric) and metric >= 0.0:
                values.append(metric)
        if row['peak_speed_mps']:
            peak_speed = float(row['peak_speed_mps'])
            if math.isfinite(peak_speed) and peak_speed >= 0.0:
                peak_speeds.append(peak_speed)
        if row['error_sign_reversals']:
            reversals.append(float(row['error_sign_reversals']))
        if row['error_variation_per_m']:
            variations.append(float(row['error_variation_per_m']))
        if maximum <= max_error_limit:
            passing.append(row)

    passed = len(rows) == trials and len(completed) == trials \
        and len(passing) == trials
    summary = {
        'completed_laps': len(completed),
        'passing_trials': len(passing),
        'mean_peak_speed_mps': (
            sum(peak_speeds) / len(peak_speeds) if peak_speeds else None),
        'mean_p95_error_m': (
            sum(p95_values) / len(p95_values) if p95_values else None),
        'worst_p95_error_m': max(p95_values) if p95_values else None,
        'mean_ate_rmse_m': (
            sum(ate_values) / len(ate_values) if ate_values else None),
        'mean_rte_1m_rmse_m': (
            sum(rte_values) / len(rte_values) if rte_values else None),
        'mean_error_sign_reversals': (
            sum(reversals) / len(reversals) if reversals else None),
        'mean_error_variation_per_m': (
            sum(variations) / len(variations) if variations else None),
        'passed': passed,
    }
    if len(rows) != trials:
        summary['stop_reason'] = (
            f'expected {trials} trial rows, found {len(rows)}')
    elif len(completed) != trials:
        summary['stop_reason'] = 'one or more laps did not complete'
    elif len(passing) != trials:
        summary['stop_reason'] = (
            'maximum cross-track error exceeded the configured limit')
    else:
        summary['stop_reason'] = 'all trials passed'
    return summary


def read_trial_rows(csv_path):
    """Read evaluator summary rows and validate required columns."""
    with csv_path.open(encoding='utf-8', newline='') as csv_file:
        reader = csv.DictReader(csv_file)
        if reader.fieldnames is None:
            raise ValueError(f'{csv_path}: evaluator produced no CSV header')
        missing = set(TRIAL_FIELDS).difference(reader.fieldnames)
        if missing:
            raise ValueError(
                f'{csv_path}: missing columns: {", ".join(sorted(missing))}')
        return list(reader)


def append_sweep_row(csv_path, row):
    """Append one speed level to the sweep result."""
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    write_header = not csv_path.exists() or csv_path.stat().st_size == 0
    with csv_path.open('a', encoding='utf-8', newline='') as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=SWEEP_FIELDS)
        if write_header:
            writer.writeheader()
        writer.writerow(row)


def speed_name(speed):
    """Return a filesystem-safe speed label."""
    label = format(speed, 'f')
    if '.' in label:
        label = label.rstrip('0').rstrip('.')
    return label.replace('.', 'p')


def parse_args(argv=None):
    """Parse speed-sweep options and evaluator settings."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--controller', choices=CONTROLLERS, required=True)
    parser.add_argument('--start-speed', type=Decimal, required=True)
    parser.add_argument('--max-speed', type=Decimal, required=True)
    parser.add_argument('--speed-step', type=Decimal, required=True)
    parser.add_argument('--trials', type=int, default=3)
    parser.add_argument(
        '--max-error', type=float, required=True,
        help='maximum allowed absolute centerline error in metres')
    parser.add_argument(
        '--output-dir', type=Path, default=Path('wyniki/speed_sweeps'))
    parser.add_argument(
        '--run-name',
        default=datetime.now().strftime('%Y%m%d_%H%M%S'))
    parser.add_argument('--track-file', type=Path)
    parser.add_argument('--track-x', type=float, default=0.7)
    parser.add_argument('--track-y', type=float, default=-2.0)
    parser.add_argument('--track-yaw', type=float, default=0.0)
    parser.add_argument('--odom-topic', default='/odom')
    parser.add_argument('--cmd-topic', default='/cmd_vel')
    parser.add_argument('--max-runtime', type=float, default=300.0)
    parser.add_argument(
        '--controller-param', action='append', default=[],
        metavar='NAME:=VALUE',
        help='additional controller parameter; speed is set by the sweep')
    parsed = parser.parse_args(argv)
    try:
        parsed.speeds = build_speeds(
            parsed.start_speed, parsed.max_speed, parsed.speed_step)
    except ValueError as error:
        parser.error(str(error))
    if parsed.trials <= 0:
        parser.error('--trials must be greater than zero')
    if not math.isfinite(parsed.max_error) or parsed.max_error <= 0.0:
        parser.error('--max-error must be greater than zero')
    if not math.isfinite(parsed.max_runtime) or parsed.max_runtime <= 0.0:
        parser.error('--max-runtime must be greater than zero')
    if any(param.partition(':=')[0].strip() == 'speed'
           for param in parsed.controller_param):
        parser.error('do not pass speed as --controller-param')
    return parsed


def main(argv=None):
    """Run increasingly fast batches until a speed level fails."""
    args = parse_args(argv)
    run_dir = args.output_dir / args.run_name
    if run_dir.exists():
        raise SystemExit(f'Output directory already exists: {run_dir}')
    run_dir.mkdir(parents=True)
    sweep_path = run_dir / 'speed_sweep.csv'
    last_passed_speed = None

    for speed in args.speeds:
        label = speed_name(speed)
        summary_path = run_dir / f'trials_{label}.csv'
        trace_path = run_dir / f'trace_{label}.csv'
        command = [
            'ros2', 'run', 'roboracer_sim', 'evaluate_controller_trials',
            '--controller', args.controller,
            '--trials', str(args.trials),
            '--csv', str(summary_path),
            '--trace-csv', str(trace_path),
            '--target-speed', str(speed),
            '--max-runtime', str(args.max_runtime),
            '--track-x', str(args.track_x),
            '--track-y', str(args.track_y),
            '--track-yaw', str(args.track_yaw),
            '--odom-topic', args.odom_topic,
            '--cmd-topic', args.cmd_topic,
            '--controller-param', f'speed:={speed}',
        ]
        if args.track_file:
            command.extend(['--track-file', str(args.track_file)])
        for parameter in args.controller_param:
            command.extend(['--controller-param', parameter])

        print(
            f'\n=== {args.controller}: target speed {speed} m/s '
            f'({args.trials} trials) ===')
        failure_reason = ''
        try:
            subprocess.run(command, check=True)
            rows = read_trial_rows(summary_path)
            summary = summarize_trials(
                rows, args.trials, args.max_error)
        except subprocess.CalledProcessError as error:
            failure_reason = f'evaluator exited with status {error.returncode}'
            summary = {
                'completed_laps': 0,
                'passing_trials': 0,
                'mean_peak_speed_mps': None,
                'mean_p95_error_m': None,
                'worst_p95_error_m': None,
                'mean_error_sign_reversals': None,
                'mean_error_variation_per_m': None,
                'passed': False,
                'stop_reason': failure_reason,
            }
        except (OSError, ValueError, csv.Error) as error:
            failure_reason = str(error)
            summary = {
                'completed_laps': 0,
                'passing_trials': 0,
                'mean_peak_speed_mps': None,
                'mean_p95_error_m': None,
                'worst_p95_error_m': None,
                'mean_error_sign_reversals': None,
                'mean_error_variation_per_m': None,
                'passed': False,
                'stop_reason': failure_reason,
            }

        row = {
            'controller': args.controller,
            'target_speed_mps': str(speed),
            'trials_requested': args.trials,
            **summary,
            'max_error_limit_m': args.max_error,
        }
        append_sweep_row(sweep_path, row)
        if summary['passed']:
            last_passed_speed = speed
            print(f'PASS: {speed} m/s')
            continue
        print(f'FAIL: {speed} m/s: {summary["stop_reason"]}')
        break

    print(f'\nSpeed sweep results: {sweep_path}')
    if last_passed_speed is None:
        print('No tested speed met the tracking criteria.')
    else:
        print(f'Highest tested passing speed: {last_passed_speed} m/s')


if __name__ == '__main__':
    main()
