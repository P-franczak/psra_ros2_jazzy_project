import pytest

from roboracer_sim.line_follower_pure_pursuit_DW import (
    LineFollowerPurePursuit,
)


def test_curve_acceleration_is_faster_on_straights_than_turns():
    straight_accel = LineFollowerPurePursuit.acceleration_for_curvature(
        1.5, 1.5, 0.0, 0.35)
    mild_curve_accel = LineFollowerPurePursuit.acceleration_for_curvature(
        1.5, 1.5, 0.2, 0.35)
    turn_accel = LineFollowerPurePursuit.acceleration_for_curvature(
        1.5, 1.5, 1.0, 0.35)

    assert straight_accel == pytest.approx(1.5)
    assert mild_curve_accel == pytest.approx(1.5)
    assert turn_accel < mild_curve_accel


def test_mild_curve_keeps_more_speed_than_tight_turn():
    mild_curve_speed = LineFollowerPurePursuit.curvature_speed(
        3.0, 2.0, 0.2, 0.35)
    turn_speed = LineFollowerPurePursuit.curvature_speed(
        3.0, 2.0, 1.0, 0.35)

    assert mild_curve_speed == pytest.approx(3.0)
    assert turn_speed < mild_curve_speed
