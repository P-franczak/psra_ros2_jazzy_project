"""Tests for reading controller comparison CSV data."""

import pytest

from roboracer_sim.plot_controller_comparison import read_completed_trials


def test_read_completed_trials_skips_incomplete_rows(tmp_path):
    """Only completed laps contribute to the chart metrics."""
    csv_path = tmp_path / 'controller.csv'
    csv_path.write_text(
        'controller,completed_lap,lap_time_s,mae_m,rmse_m,ate_rmse_m,'
        'rte_1m_rmse_m,p95_m\n'
        'stanley,True,120,0.03,0.04,0.05,0.02,0.09\n'
        'stanley,False,,0.3,0.4,0.5,0.6,0.7\n',
        encoding='utf-8',
    )

    label, values = read_completed_trials('Stanley', csv_path)

    assert label == 'Stanley'
    assert values == {
        'lap_time_s': [120.0],
        'mae_m': [0.03],
        'rmse_m': [0.04],
        'ate_rmse_m': [0.05],
        'rte_1m_rmse_m': [0.02],
        'p95_m': [0.09],
    }


def test_read_completed_trials_rejects_csv_without_successful_lap(tmp_path):
    """Do not generate misleading zero-valued comparison data."""
    csv_path = tmp_path / 'controller.csv'
    csv_path.write_text(
        'controller,completed_lap,lap_time_s,mae_m,rmse_m,ate_rmse_m,'
        'rte_1m_rmse_m,p95_m\n'
        'stanley,False,,0.3,0.4,0.5,0.6,0.7\n',
        encoding='utf-8',
    )

    with pytest.raises(ValueError, match='no completed laps'):
        read_completed_trials('Stanley', csv_path)
