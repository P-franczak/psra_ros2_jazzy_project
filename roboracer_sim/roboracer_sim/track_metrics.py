"""Pure-Python helpers for loading and evaluating a track centerline."""

import math
import re


_VERTEX_PATTERN = re.compile(
    r'vertex\s+([-+\deE.]+)\s+([-+\deE.]+)\s+([-+\deE.]+)')


def load_centerline(stl_path):
    """Extract centerline points from paired edges in an ASCII ribbon STL."""
    contents = stl_path.read_text(encoding='ascii')
    vertices = [
        tuple(float(value) for value in match)
        for match in _VERTEX_PATTERN.findall(contents)
    ]
    if len(vertices) < 6 or len(vertices) % 6:
        raise ValueError(
            f'{stl_path} is not a triangulated centerline ribbon STL')

    points = []
    for index in range(0, len(vertices), 6):
        left, right = vertices[index], vertices[index + 1]
        if not all(math.isfinite(value) for value in left + right):
            raise ValueError(f'{stl_path} contains a non-finite vertex')
        points.append(((left[0] + right[0]) / 2.0,
                       (left[1] + right[1]) / 2.0))
    return points


def transform_centerline(points, x_offset, y_offset, yaw):
    """Transform local centerline points into the world frame."""
    cosine = math.cos(yaw)
    sine = math.sin(yaw)
    return [
        (x_offset + cosine * x - sine * y,
         y_offset + sine * x + cosine * y)
        for x, y in points
    ]


def build_segments(points):
    """Build closed-path segments with cumulative arc length."""
    if len(points) < 2:
        raise ValueError('Centerline must contain at least two points')
    segments = []
    cumulative = 0.0
    for index, start in enumerate(points):
        end = points[(index + 1) % len(points)]
        dx = end[0] - start[0]
        dy = end[1] - start[1]
        length_squared = dx * dx + dy * dy
        if length_squared <= 1e-12:
            continue
        length = math.sqrt(length_squared)
        segments.append((
            start[0], start[1], dx, dy, length_squared, length, cumulative))
        cumulative += length
    if not segments:
        raise ValueError('Centerline has no segments with non-zero length')
    return segments, cumulative


def project_to_path(x, y, segments, path_length, predicted_progress=None):
    """Return nearest segment progress and signed lateral centerline error."""
    candidates = []
    nearest_distance = math.inf
    for x0, y0, dx, dy, length_squared, length, cumulative in segments:
        fraction = ((x - x0) * dx + (y - y0) * dy) / length_squared
        fraction = max(0.0, min(1.0, fraction))
        projected_x = x0 + fraction * dx
        projected_y = y0 + fraction * dy
        offset_x = x - projected_x
        offset_y = y - projected_y
        distance = math.hypot(offset_x, offset_y)
        progress = cumulative + fraction * length
        signed_error = (dx * offset_y - dy * offset_x) / length
        candidates.append((distance, progress, signed_error))
        nearest_distance = min(nearest_distance, distance)

    eligible = [
        candidate for candidate in candidates
        if candidate[0] <= nearest_distance + 0.2
    ]
    if predicted_progress is None:
        return min(eligible, key=lambda candidate: candidate[0])[1:]

    def progress_difference(candidate):
        difference = candidate[1] - predicted_progress
        return abs((difference + path_length / 2.0) % path_length
                   - path_length / 2.0)

    _, progress, signed_error = min(eligible, key=progress_difference)
    return progress, signed_error


def point_at_progress(progress, segments, path_length):
    """Return centerline coordinates at a cumulative path distance."""
    distance = progress % path_length
    for x0, y0, dx, dy, _, length, cumulative in segments:
        if distance <= cumulative + length:
            fraction = (distance - cumulative) / length
            return x0 + fraction * dx, y0 + fraction * dy
    x0, y0, dx, dy, _, length, cumulative = segments[0]
    fraction = (distance - cumulative) / length
    return x0 + fraction * dx, y0 + fraction * dy
