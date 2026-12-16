"""Tests for reading controller speed sweep results."""

from roboracer_sim.plot_controller_speed_sweeps import (
    plot_sweeps,
    read_sweep,
)


def test_read_sweep_returns_highest_speed_that_passed(tmp_path):
    """Ignore failed levels and report the highest passing target speed."""
    sweep = tmp_path / 'sweep.csv'
    sweep.write_text(
        'target_speed_mps,mean_peak_speed_mps,passed\n'
        '0.5,0.48,True\n'
        '0.6,0.58,True\n'
        '0.7,,False\n',
        encoding='utf-8',
    )

    assert read_sweep('Stanley', sweep) == ('Stanley', (0.6, 0.58))


def test_plot_sweeps_writes_speed_comparison(tmp_path):
    """Render target and measured passing speeds to a PNG."""
    output = tmp_path / 'speeds.png'

    plot_sweeps(
        [('Stanley', (0.8, 0.76)), ('Pure Pursuit', None)], output)

    assert output.is_file()
    assert output.stat().st_size > 0
