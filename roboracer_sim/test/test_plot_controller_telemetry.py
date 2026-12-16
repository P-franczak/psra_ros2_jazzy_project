"""Tests for controller telemetry CSV loading."""

from roboracer_sim.plot_controller_telemetry import (
    plot_telemetry,
    read_trace,
)


def test_read_trace_groups_samples_by_trial_and_sorts_time(tmp_path):
    """Load trial rows and order samples by elapsed time."""
    trace = tmp_path / 'trace.csv'
    trace.write_text(
        'trial,target_speed_mps,elapsed_s,x_m,y_m,actual_speed_mps,'
        'path_progress_m,reference_x_m,reference_y_m,signed_error_m,'
        'error_sign_reversals,completed_lap\n'
        '1,1.0,1.0,1,0,0.9,1,1,0,0.1,2,True\n'
        '1,1.0,0.0,0,0,0.8,0,0,0,0.0,2,True\n',
        encoding='utf-8',
    )

    label, trials = read_trace('Stanley', trace)

    assert label == 'Stanley'
    assert [sample['elapsed_s'] for sample in trials['1']] == [0.0, 1.0]
    assert all(sample['completed_lap'] for sample in trials['1'])


def test_plot_telemetry_writes_chart(tmp_path):
    """Render the path, speed, and error panels to a PNG."""
    samples = [
        {
            'elapsed_s': 0.0,
            'x_m': 0.0,
            'y_m': 0.0,
            'actual_speed_mps': 0.8,
            'path_progress_m': 0.0,
            'reference_x_m': 0.0,
            'reference_y_m': 0.0,
            'signed_error_m': 0.0,
            'target_speed_mps': 1.0,
            'error_sign_reversals': 1.0,
        },
        {
            'elapsed_s': 1.0,
            'x_m': 1.0,
            'y_m': 0.1,
            'actual_speed_mps': 0.9,
            'path_progress_m': 1.0,
            'reference_x_m': 1.0,
            'reference_y_m': 0.0,
            'signed_error_m': 0.1,
            'target_speed_mps': 1.0,
            'error_sign_reversals': 1.0,
        },
    ]
    output = tmp_path / 'telemetry.png'

    plot_telemetry(
        [('Controller', {'1': samples})], output, error_tolerance=0.2)

    assert output.is_file()
    assert output.stat().st_size > 0
