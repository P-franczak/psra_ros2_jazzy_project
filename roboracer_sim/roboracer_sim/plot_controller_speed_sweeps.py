"""Compare highest passing target speeds from controller sweeps."""

import argparse
import csv
import math
from pathlib import Path


def parse_sweep_spec(spec):
    """Parse a controller label and speed-sweep CSV from LABEL=PATH."""
    label, separator, path = spec.partition('=')
    if not separator or not label.strip() or not path.strip():
        raise argparse.ArgumentTypeError(
            'sweep input must use the form LABEL=PATH')
    return label.strip(), Path(path.strip())


def read_sweep(label, csv_path):
    """Return highest passing target speed and its measured peak speed."""
    passed_speeds = []
    with csv_path.open(encoding='utf-8', newline='') as csv_file:
        reader = csv.DictReader(csv_file)
        if reader.fieldnames is None:
            raise ValueError(f'{csv_path}: CSV file is empty')
        missing_fields = {
            'target_speed_mps', 'mean_peak_speed_mps', 'passed',
        }.difference(
            reader.fieldnames)
        if missing_fields:
            raise ValueError(
                f'{csv_path}: missing columns: '
                f'{", ".join(sorted(missing_fields))}')
        for line_number, row in enumerate(reader, start=2):
            passed = row['passed'].strip().lower()
            if passed not in ('true', '1', 'yes', 'false', '0', 'no'):
                raise ValueError(
                    f'{csv_path}:{line_number}: invalid passed value')
            if passed in ('false', '0', 'no'):
                continue
            try:
                speed = float(row['target_speed_mps'])
            except (TypeError, ValueError) as error:
                raise ValueError(
                    f'{csv_path}:{line_number}: invalid target speed'
                ) from error
            if not math.isfinite(speed) or speed <= 0.0:
                raise ValueError(
                    f'{csv_path}:{line_number}: target speed must be positive')
            try:
                actual_peak = float(row['mean_peak_speed_mps'])
            except (TypeError, ValueError) as error:
                raise ValueError(
                    f'{csv_path}:{line_number}: invalid measured peak speed'
                ) from error
            if not math.isfinite(actual_peak) or actual_peak < 0.0:
                raise ValueError(
                    f'{csv_path}:{line_number}: measured peak speed must '
                    'be finite and non-negative')
            passed_speeds.append((speed, actual_peak))
    if not passed_speeds:
        return label, None, None
    return label, max(passed_speeds, key=lambda value: value[0])


def plot_sweeps(results, output_path, show=False):
    """Plot highest passing target and measured speeds for each controller."""
    import matplotlib

    if not show:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    labels = [label for label, _ in results]
    target_speeds = [
        result[1][0] if result[1] else 0.0 for result in results]
    actual_speeds = [
        result[1][1] if result[1] else 0.0 for result in results]
    figure, axis = plt.subplots(figsize=(max(8, len(labels) * 1.8), 5))
    positions = list(range(len(labels)))
    width = 0.36
    target_bars = axis.bar(
        [position - width / 2.0 for position in positions],
        target_speeds, width, label='Target cruise speed',
        color='steelblue', alpha=0.8)
    actual_bars = axis.bar(
        [position + width / 2.0 for position in positions],
        actual_speeds, width, label='Measured peak speed',
        color='darkorange', alpha=0.8)
    for bar, speed in zip(target_bars, target_speeds):
        annotation = f'{speed:.2f}' if speed else 'No passing speed'
        axis.annotate(
            annotation,
            (bar.get_x() + bar.get_width() / 2.0, bar.get_height()),
            xytext=(0, 4), textcoords='offset points',
            ha='center', va='bottom',
        )
    for bar, speed, target in zip(
            actual_bars, actual_speeds, target_speeds):
        if target:
            axis.annotate(
                f'{speed:.2f}',
                (bar.get_x() + bar.get_width() / 2.0, bar.get_height()),
                xytext=(0, 4), textcoords='offset points',
                ha='center', va='bottom',
            )
    axis.set_xticks(positions, labels)
    axis.set_title('Highest tested speed meeting tracking criteria')
    axis.set_ylabel('Speed (m/s)')
    axis.set_ylim(bottom=0)
    axis.grid(axis='y', alpha=0.25)
    axis.legend()
    figure.tight_layout()
    output_path.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(output_path, dpi=160, bbox_inches='tight')
    if show:
        plt.show()
    plt.close(figure)


def main(args=None):
    """Load speed-sweep CSVs and create a comparison chart."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--sweep', action='append', required=True, metavar='LABEL=PATH',
        help='speed-sweep CSV; repeat for each controller')
    parser.add_argument(
        '--output', type=Path, default=Path('controller_speed_comparison.png'))
    parser.add_argument('--show', action='store_true')
    parsed = parser.parse_args(args)
    try:
        specs = [parse_sweep_spec(spec) for spec in parsed.sweep]
        labels = [label for label, _ in specs]
        if len(set(labels)) != len(labels):
            parser.error('each --sweep input must have a unique label')
        results = [read_sweep(label, path) for label, path in specs]
    except (OSError, ValueError, argparse.ArgumentTypeError) as error:
        parser.error(str(error))
    plot_sweeps(results, parsed.output, parsed.show)
    print(f'Speed comparison chart saved to {parsed.output}')


if __name__ == '__main__':
    main()
