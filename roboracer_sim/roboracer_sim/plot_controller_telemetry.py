"""Plot controller paths, measured speeds, and tracking errors over time."""

import argparse
import csv
import math
from pathlib import Path


TRACE_FIELDS = (
    'trial',
    'target_speed_mps',
    'elapsed_s',
    'x_m',
    'y_m',
    'actual_speed_mps',
    'path_progress_m',
    'reference_x_m',
    'reference_y_m',
    'signed_error_m',
    'error_sign_reversals',
    'completed_lap',
)


def parse_trace_spec(spec):
    """Parse a comparison label and telemetry path from LABEL=PATH."""
    label, separator, path = spec.partition('=')
    if not separator or not label.strip() or not path.strip():
        raise argparse.ArgumentTypeError(
            'trace input must use the form LABEL=PATH')
    return label.strip(), Path(path.strip())


def read_trace(label, trace_path):
    """Load and validate trace rows, grouped by trial."""
    trials = {}
    with trace_path.open(encoding='utf-8', newline='') as csv_file:
        reader = csv.DictReader(csv_file)
        if reader.fieldnames is None:
            raise ValueError(f'{trace_path}: CSV file is empty')
        missing_fields = set(TRACE_FIELDS).difference(reader.fieldnames)
        if missing_fields:
            missing = ', '.join(sorted(missing_fields))
            raise ValueError(
                f'{trace_path}: missing telemetry columns: {missing}')

        for line_number, row in enumerate(reader, start=2):
            completed = row['completed_lap'].strip().lower()
            if completed not in ('true', '1', 'yes', 'false', '0', 'no'):
                raise ValueError(
                    f'{trace_path}:{line_number}: invalid completed_lap')
            sample = {'completed_lap': completed in ('true', '1', 'yes')}
            for field in TRACE_FIELDS:
                if field in ('trial', 'completed_lap'):
                    continue
                try:
                    value = float(row[field])
                except (TypeError, ValueError) as error:
                    if field == 'target_speed_mps' and not row[field]:
                        value = math.nan
                    else:
                        raise ValueError(
                            f'{trace_path}:{line_number}: invalid {field}'
                        ) from error
                if not math.isfinite(value) and field != 'target_speed_mps':
                    raise ValueError(
                        f'{trace_path}:{line_number}: {field} must be finite')
                sample[field] = value
            trial = row['trial']
            trials.setdefault(trial, []).append(sample)

    if not trials:
        raise ValueError(f'{trace_path}: no telemetry samples found')
    for samples in trials.values():
        samples.sort(key=lambda sample: sample['elapsed_s'])
    return label, trials


def plot_telemetry(series, output_path, error_tolerance=None, show=False):
    """Save a trajectory, speed, and tracking-error comparison figure."""
    import matplotlib

    if not show:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    from matplotlib.collections import LineCollection
    from matplotlib.colors import Normalize
    from matplotlib.cm import ScalarMappable

    palette = plt.get_cmap('tab10')
    colors = [palette(index % 10) for index in range(len(series))]
    figure, axes = plt.subplots(1, 3, figsize=(18, 6))
    path_axis, speed_axis, error_axis = axes
    max_elapsed = max(
        sample['elapsed_s']
        for _, trials in series
        for samples in trials.values()
        for sample in samples
    )
    norm = Normalize(vmin=0.0, vmax=max(max_elapsed, 1e-9))
    reference = series[0][1]
    reference_samples = next(iter(reference.values()))
    ordered_reference = sorted(
        reference_samples, key=lambda sample: sample['path_progress_m'])
    path_axis.plot(
        [sample['reference_x_m'] for sample in ordered_reference],
        [sample['reference_y_m'] for sample in ordered_reference],
        color='black', linewidth=1.5, label='Ground-truth centerline',
        zorder=1,
    )

    for (label, trials), color in zip(series, colors):
        target_speeds = set()
        for trial, samples in trials.items():
            x_values = [sample['x_m'] for sample in samples]
            y_values = [sample['y_m'] for sample in samples]
            if len(samples) > 1:
                points = list(zip(x_values, y_values))
                segments = [
                    (points[index], points[index + 1])
                    for index in range(len(points) - 1)
                ]
                collection = LineCollection(
                    segments, cmap='viridis', norm=norm, linewidth=1.8,
                    alpha=0.8, zorder=2,
                )
                collection.set_array([
                    (samples[index]['elapsed_s']
                     + samples[index + 1]['elapsed_s']) / 2.0
                    for index in range(len(samples) - 1)
                ])
                path_axis.add_collection(collection)
            path_axis.plot(
                x_values, y_values, color=color, alpha=0.18, linewidth=0.6)

            elapsed = [sample['elapsed_s'] for sample in samples]
            speeds = [sample['actual_speed_mps'] for sample in samples]
            errors = [sample['signed_error_m'] for sample in samples]
            speed_axis.plot(elapsed, speeds, color=color, alpha=0.8)
            reversal_count = int(samples[-1]['error_sign_reversals'])
            error_axis.plot(
                elapsed, errors, color=color, alpha=0.8,
                label=f'{label} trial {trial}: {reversal_count} reversals')
            target_speeds.update(
                sample['target_speed_mps'] for sample in samples
                if math.isfinite(sample['target_speed_mps'])
            )

        if len(target_speeds) == 1:
            speed = next(iter(target_speeds))
            speed_axis.axhline(
                speed, color=color, linestyle='--', alpha=0.55)

    path_axis.set_title('Robot path')
    path_axis.set_xlabel('x (m)')
    path_axis.set_ylabel('y (m)')
    path_axis.set_aspect('equal', adjustable='datalim')
    path_axis.grid(alpha=0.2)
    path_axis.legend(handles=[
        Line2D([0], [0], color='black', label='Ground-truth centerline'),
        *[
            Line2D([0], [0], color=color, label=label)
            for (label, _), color in zip(series, colors)
        ],
    ])

    speed_axis.set_title('Measured speed')
    speed_axis.set_xlabel('Elapsed time (s)')
    speed_axis.set_ylabel('Speed (m/s)')
    speed_axis.grid(alpha=0.2)

    error_axis.set_title('Signed cross-track error')
    error_axis.set_xlabel('Elapsed time (s)')
    error_axis.set_ylabel('Lateral error (m)')
    error_axis.grid(alpha=0.2)
    if error_tolerance is not None:
        error_axis.axhline(
            error_tolerance, color='black', linestyle='--', alpha=0.5)
        error_axis.axhline(
            -error_tolerance, color='black', linestyle='--', alpha=0.5)
    error_axis.legend(fontsize='small')

    figure.colorbar(
        ScalarMappable(norm=norm, cmap='viridis'),
        ax=path_axis, label='Elapsed time (s)')
    figure.legend(
        handles=[
            Line2D([0], [0], color=color, label=label)
            for (label, _), color in zip(series, colors)
        ] + [
            Line2D([0], [0], color='gray', linestyle='--',
                   label='Target speed'),
        ],
        loc='upper center', ncol=len(series) + 1,
    )
    figure.suptitle('Controller tracking telemetry')
    figure.tight_layout(rect=(0, 0, 1, 0.92))
    output_path.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(output_path, dpi=160, bbox_inches='tight')
    if show:
        plt.show()
    plt.close(figure)


def main(args=None):
    """Load trace CSVs and write a telemetry comparison chart."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--trace', action='append', required=True, metavar='LABEL=PATH',
        help='telemetry CSV input; repeat for each controller')
    parser.add_argument(
        '--output', type=Path, default=Path('controller_telemetry.png'),
        help='output PNG path')
    parser.add_argument(
        '--error-tolerance', type=float,
        help='draw the allowed signed cross-track error band in metres')
    parser.add_argument(
        '--show', action='store_true',
        help='also open the chart in an interactive window')
    parsed = parser.parse_args(args)
    if (parsed.error_tolerance is not None
            and parsed.error_tolerance <= 0.0):
        parser.error('--error-tolerance must be greater than zero')

    try:
        specs = [parse_trace_spec(spec) for spec in parsed.trace]
        labels = [label for label, _ in specs]
        if len(set(labels)) != len(labels):
            parser.error('each --trace input must have a unique label')
        series = [
            read_trace(label, trace_path)
            for label, trace_path in specs
        ]
    except (OSError, ValueError, argparse.ArgumentTypeError) as error:
        parser.error(str(error))

    plot_telemetry(
        series, parsed.output, parsed.error_tolerance, parsed.show)
    print(f'Telemetry chart saved to {parsed.output}')


if __name__ == '__main__':
    main()
