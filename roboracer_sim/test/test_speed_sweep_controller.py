"""Tests for speed sweep criteria and range generation."""

from decimal import Decimal

import pytest

from roboracer_sim.speed_sweep_controller import (
    build_speeds,
    speed_name,
    summarize_trials,
)


def test_build_speeds_includes_only_steps_not_above_maximum():
    """Generate exact decimal speeds without floating-point drift."""
    assert build_speeds(
        Decimal('0.5'), Decimal('0.8'), Decimal('0.1')) == [
            Decimal('0.5'), Decimal('0.6'),
            Decimal('0.7'), Decimal('0.8'),
        ]


def test_summarize_trials_requires_all_trials_and_error_limits():
    """A speed passes only when every requested lap satisfies criteria."""
    rows = [
        {
            'completed_lap': 'True',
            'p95_m': '0.08',
            'ate_rmse_m': '0.10',
            'rte_1m_rmse_m': '0.05',
            'max_error_m': '0.12',
            'peak_speed_mps': '0.9',
            'error_sign_reversals': '3',
            'error_variation_per_m': '0.01',
        },
        {
            'completed_lap': 'True',
            'p95_m': '0.90',
            'ate_rmse_m': '0.20',
            'rte_1m_rmse_m': '0.07',
            'max_error_m': '0.14',
            'peak_speed_mps': '0.92',
            'error_sign_reversals': '2',
            'error_variation_per_m': '0.02',
        },
    ]

    result = summarize_trials(rows, 2, 0.15)

    assert result['passed']
    assert result['completed_laps'] == 2
    assert result['passing_trials'] == 2
    assert result['mean_peak_speed_mps'] == 0.91
    assert result['mean_p95_error_m'] == 0.49
    assert result['mean_ate_rmse_m'] == pytest.approx(0.15)
    assert result['mean_rte_1m_rmse_m'] == pytest.approx(0.06)
    assert result['mean_error_sign_reversals'] == 2.5

    rows[1]['max_error_m'] = '0.16'
    result = summarize_trials(rows, 2, 0.15)
    assert not result['passed']
    assert result['passing_trials'] == 1


def test_speed_name_preserves_integer_trailing_zero():
    """Keep distinct integer speed labels such as 1 and 10."""
    assert speed_name(Decimal('10.0')) == '10'
