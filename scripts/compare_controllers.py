"""Create comparison plots from controller evaluation result files."""

import re
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt

CONTROLLER_LABELS = {
    'wall_pid_controller': 'Wall PID',
    'line_follower_pure_pursuit': 'Pure Pursuit',
    'line_follower_pure_pursuit_DW': 'Pure Pursuit DW',
    'line_follower_stanley': 'Stanley',
}

RESULT_PATTERNS = {
    'controller': r'^Regulator:\s*(.+)$',
    'status': r'^Status:\s*(.+)$',
    'time': r'^Czas okrążenia:\s*([\d.]+)\s*s$',
    'MAE': r'^Błąd średni bezwzględny:\s*([\d.]+)\s*m$',
    'RMSE': r'^RMSE odchyłki od centerline:\s*([\d.]+)\s*m$',
    'P95': r'^95\. percentyl błędu:\s*([\d.]+)\s*m$',
    'MAX': r'^Maksymalna odchyłka:\s*([\d.]+)\s*m$',
    'samples': r'^Próbki ground truth:\s*(\d+)$',
}


def parse_result_file(path):
    """Read one completed evaluation summary and return its metrics."""
    content = path.read_text(encoding='utf-8')
    result = {}
    for key, pattern in RESULT_PATTERNS.items():
        match = re.search(pattern, content, re.MULTILINE)
        if match:
            value = match.group(1)
            result[key] = value if key in ('controller', 'status') else (
                int(value) if key == 'samples' else float(value))

    required = set(RESULT_PATTERNS)
    missing = required - result.keys()
    if missing:
        raise ValueError(
            f'{path}: brak wymaganych pól: {", ".join(sorted(missing))}')
    if result['status'] != 'one lap completed':
        raise ValueError(
            f'{path}: ewaluacja nie zakończyła pełnego okrążenia '
            f'(status: {result["status"]})')
    if result['samples'] <= 0:
        raise ValueError(f'{path}: liczba próbek musi być większa od zera')
    return result


def load_results(results_dir):
    """Load and validate all controller result files in a directory."""
    result_files = sorted(results_dir.glob('*_results.txt'))
    if not result_files:
        raise FileNotFoundError(
            f'Nie znaleziono plików *_results.txt w {results_dir}')

    controllers = []
    results = []
    for path in result_files:
        result = parse_result_file(path)
        if path.stem != f'{result["controller"]}_results':
            raise ValueError(
                f'{path}: nazwa pliku nie odpowiada regulatorowi '
                f'{result["controller"]}')
        controllers.append(
            CONTROLLER_LABELS.get(result['controller'], result['controller']))
        results.append(result)
    return controllers, results


def main():
    results_dir = Path.cwd() / 'src/controllers_results'
    controllers, results = load_results(results_dir)
    x = np.arange(len(controllers))
    data = {
        key: [result[key] for result in results]
        for key in ('time', 'MAE', 'RMSE', 'P95', 'MAX', 'samples')
    }

    fig, ax = plt.subplots(figsize=(11, 6))
    width = 0.19
    metrics = [
        ('MAE', 'MAE'),
        ('RMSE', 'RMSE'),
        ('P95', '95th percentile'),
        ('MAX', 'Maximum error'),
    ]
    for i, (key, label) in enumerate(metrics):
        bars = ax.bar(x + (i - 1.5) * width, data[key], width, label=label)
        ax.bar_label(bars, fmt='%.3f', fontsize=8, padding=2)
    ax.set_title('Tracking Error Comparison')
    ax.set_ylabel('Error [m]')
    ax.set_xlabel('Controller')
    ax.set_xticks(x)
    ax.set_xticklabels(controllers)
    ax.grid(axis='y', alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(results_dir / '01_error_comparison.png', dpi=300)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(9, 5))
    bars = ax.bar(controllers, data['time'])
    ax.bar_label(bars, fmt='%.2f s', padding=4)
    ax.set_title('Lap Time Comparison')
    ax.set_ylabel('Lap time [s]')
    ax.set_xlabel('Controller')
    ax.grid(axis='y', alpha=0.3)
    fig.tight_layout()
    fig.savefig(results_dir / '02_lap_time.png', dpi=300)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(9, 6))
    for i, name in enumerate(controllers):
        ax.scatter(data['time'][i], data['RMSE'][i], s=120)
        ax.annotate(
            name, (data['time'][i], data['RMSE'][i]),
            xytext=(8, 8), textcoords='offset points', fontsize=10)
    ax.set_title('Accuracy vs Lap Time')
    ax.set_xlabel('Lap time [s]')
    ax.set_ylabel('RMSE [m]')
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(results_dir / '03_accuracy_vs_time.png', dpi=300)
    plt.close(fig)

    normalized = {
        'Lap time': data['time'],
        'MAE': data['MAE'],
        'RMSE': data['RMSE'],
        'P95': data['P95'],
        'Maximum error': data['MAX'],
    }
    fig, ax = plt.subplots(figsize=(11, 6))
    width = 0.15
    for i, (name, values) in enumerate(normalized.items()):
        values = np.asarray(values)
        values = values / np.max(values)
        ax.bar(x + (i - 2) * width, values, width, label=name)
    ax.set_title('Normalized Controller Performance')
    ax.set_ylabel('Normalized value')
    ax.set_xlabel('Controller')
    ax.set_xticks(x)
    ax.set_xticklabels(controllers)
    ax.set_ylim(0, 1.2)
    ax.grid(axis='y', alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(results_dir / '04_normalized_comparison.png', dpi=300)
    plt.close(fig)
    print(f'Wykresy zapisano w: {results_dir}')


if __name__ == '__main__':
    main()