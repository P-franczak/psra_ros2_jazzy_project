"""Tests for centerline parsing and trajectory error calculations."""

import math
import tempfile
from pathlib import Path

from roboracer_sim.track_metrics import (
    build_segments,
    load_centerline,
    point_at_progress,
    project_to_path,
    transform_centerline,
)


def test_load_centerline_reads_ribbon_midpoints():
    """Recover the center point from each pair of ribbon triangles."""
    stl = (
        'solid centerline\n'
        'facet normal 0 0 1\nouter loop\n'
        'vertex 0 1 0\nvertex 0 -1 0\nvertex 1 -1 0\n'
        'endloop\nendfacet\n'
        'facet normal 0 0 1\nouter loop\n'
        'vertex 0 1 0\nvertex 1 -1 0\nvertex 1 1 0\n'
        'endloop\nendfacet\n'
        'endsolid centerline\n'
    )
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / 'centerline.stl'
        path.write_text(stl, encoding='ascii')
        assert load_centerline(path) == [(0.0, 0.0)]


def test_project_to_path_returns_signed_lateral_error():
    """Measure signed error and progress on a closed square path."""
    segments, length = build_segments([
        (0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0),
    ])
    progress, error = project_to_path(0.5, 0.2, segments, length)
    assert math.isclose(progress, 0.5)
    assert math.isclose(error, 0.2)


def test_point_at_progress_returns_centerline_position():
    """Map cumulative progress back to the corresponding path position."""
    segments, length = build_segments([
        (0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0),
    ])
    point = point_at_progress(1.5, segments, length)
    assert math.isclose(point[0], 1.0)
    assert math.isclose(point[1], 0.5)


def test_transform_centerline_applies_translation_and_rotation():
    """Place local centerline points in the world frame."""
    result = transform_centerline([(1.0, 0.0)], 2.0, 3.0, math.pi / 2.0)
    assert math.isclose(result[0][0], 2.0)
    assert math.isclose(result[0][1], 4.0)
