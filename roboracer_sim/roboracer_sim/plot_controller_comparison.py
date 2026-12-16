"""Plot completed controller trials from evaluator CSV files."""

import argparse
import csv
import math
from pathlib import Path


METRICS = (
    ('lap_time_s', 'Lap time', 's'),
    ('mae_m', 'MAE', 'm'),
    ('rmse_m', 'RMSE', 'm'),
    ('ate_rmse_m', 'ATE RMSE', 'm'),
    ('rte_1m_rmse_m', 'RTE RMSE (1 m)', 'm'),
    ('p95_m', 'P95 error', 'm'),
)


def parse_csv_spec(spec):
    """Parse a comparison label and CSV path from LABEL=PATH."""
    label, separator, path = spec.partition('=')
    if not separator or not label.strip() or not path.strip():
        raise argparse.ArgumentTypeError(
            'CSV input must use the form LABEL=PATH')
    return label.strip(), Path(path.strip())


def read_completed_trials(label, csv_path):
    """Read comparable metrics, excluding trials that did not finish a lap."""
    values = {field: [] for field, _, _ in METRICS}
    required_fields = {
        'controller', 'completed_lap',
        *(field for field, _, _ in METRICS),
    }

    with csv_path.open(encoding='utf-8', newline='') as csv_file:
        reader = csv.DictReader(csv_file)
        if reader.fieldnames is None:
            raise ValueError(f'{csv_path}: CSV file is empty')
        missing_fields = required_fields.difference(reader.fieldnames)
        if missing_fields:
            missing = ', '.join(sorted(missing_fields))
            raise ValueError(f'{csv_path}: missing CSV columns: {missing}')

        for line_number, row in enumerate(reader, start=2):
            completed = row['completed_lap'].strip().lower()
            if completed not in ('true', '1', 'yes', 'false', '0', 'no'):
                raise ValueError(
                    f'{csv_path}:{line_number}: invalid completed_lap value')
            if completed in ('false', '0', 'no'):
                continue

            for field, _, _ in METRICS:
                try:
                    value = float(row[field])
                except (TypeError, ValueError) as error:
                    raise ValueError(
                        f'{csv_path}:{line_number}: invalid {field} value'
                    ) from error
                if not math.isfinite(value):
                    raise ValueError(
                        f'{csv_path}:{line_number}: {field} must be finite')
                values[field].append(value)

    if not values['lap_time_s']:
        raise ValueError(f'{csv_path}: no completed laps to compare')
    return label, values


def plot_comparison(series, output_path, show=False):
    """Create and save a six-metric controller comparison chart."""
    import matplotlib

    if not show:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    figure, axes = plt.subplots(2, 3, figsize=(16, 8))
    for axis, (field, title, unit) in zip(axes.flat, METRICS):
        labels = [label for label, _ in series]
        samples = [data[field] for _, data in series]
        means = [sum(values) / len(values) for values in samples]
        deviations = [
            (sum((value - mean) ** 2 for value in values)
             / (len(values) - 1)) ** 0.5
            if len(values) > 1 else 0.0
            for values, mean in zip(samples, means)
        ]
        positions = list(range(len(labels)))
        bars = axis.bar(
            positions, means, yerr=deviations, capsize=4, alpha=0.75)
        for position, values, bar in zip(positions, samples, bars):
            axis.scatter(
                [position] * len(values), values,
                color=bar.get_facecolor(), edgecolors='black',
                linewidths=0.4, zorder=3,
            )
        axis.set_xticks(
            positions,
            [f'{label}\n(n={len(values)})'
             for label, values in zip(labels, samples)],
        )
        axis.set_title(title)
        axis.set_ylabel(unit)
        axis.grid(axis='y', alpha=0.25)

    figure.suptitle('Controller comparison (completed laps)')
    figure.tight_layout()
    output_path.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(output_path, dpi=160, bbox_inches='tight')
    if show:
        plt.show()
    plt.close(figure)


def main(args=None):
    """Load CSV inputs and generate the comparison chart."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--csv', action='append', required=True, metavar='LABEL=PATH',
        help='CSV input and chart label; repeat for each controller')
    parser.add_argument(
        '--output', type=Path, default=Path('controller_comparison.png'),
        help='output PNG path (default: controller_comparison.png)')
    parser.add_argument(
        '--show', action='store_true',
        help='also open the chart in an interactive window')
    parsed = parser.parse_args(args)

    try:
        specs = [parse_csv_spec(spec) for spec in parsed.csv]
        labels = [label for label, _ in specs]
        if len(set(labels)) != len(labels):
            parser.error('each --csv input must have a unique label')
        series = [
            read_completed_trials(label, csv_path)
            for label, csv_path in specs
        ]
    except (OSError, ValueError, argparse.ArgumentTypeError) as error:
        parser.error(str(error))

    plot_comparison(series, parsed.output, parsed.show)
    print(f'Chart saved to {parsed.output}')


if __name__ == '__main__':
    main()
