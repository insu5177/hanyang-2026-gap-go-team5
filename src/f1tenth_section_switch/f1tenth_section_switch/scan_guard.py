"""Project the newly swept vehicle footprint into measured LiDAR sectors."""

from bisect import bisect_right
import math

import numpy as np


class BeamCoverage:
    def __init__(self, angles, ranges, measured, increment, range_min, range_max):
        self.angles = angles
        self.ranges = ranges
        self.measured = measured
        self.range_min = range_min
        self.range_max = range_max
        known_angles = angles[measured]
        self.known_angles = np.concatenate((known_angles - math.tau, known_angles, known_angles + math.tau))
        self.clear_distance = np.tile(ranges[measured], 3)
        self.ray_cosine = np.cos(self.known_angles)
        self.ray_sine = np.sin(self.known_angles)
        half_step = abs(increment) / 2
        spans = []
        # Copies on either side of the seam allow an interval to cross ±pi.
        for angle in self.known_angles:
            low, high = angle - half_step, angle + half_step
            if spans and low <= spans[-1][1] + 1e-8:
                spans[-1][1] = max(spans[-1][1], high)
            else:
                spans.append([low, high])
        self.starts = [span[0] for span in spans]
        self.ends = [span[1] for span in spans]

    def covers(self, polygon, lidar_offset, min_boundary_distance, *, details=None):
        points = [(x - lidar_offset, y) for x, y in polygon]
        farthest = max(math.hypot(x, y) for x, y in points)
        if farthest > self.range_max:
            if details is not None:
                details['coverage_reason'] = 'beyond_max_range'
            return False
        if self.range_min > min_boundary_distance:
            previous = points[-1]
            for point in points:
                dx, dy = point[0] - previous[0], point[1] - previous[1]
                length_squared = dx*dx + dy*dy
                t = (-(previous[0]*dx + previous[1]*dy) / length_squared if length_squared else 0.)
                t = max(0., min(1., t))
                if math.hypot(previous[0] + t*dx, previous[1] + t*dy) < self.range_min:
                    if details is not None:
                        details['coverage_reason'] = 'inside_min_range'
                    return False
                previous = point
        angles = [math.atan2(y, x) for x, y in points]
        first = angles[0]
        unwrapped = [first + (angle - first + math.pi) % math.tau - math.pi for angle in angles]
        low, high = min(unwrapped), max(unwrapped)
        index = bisect_right(self.starts, low + 1e-8) - 1
        if index < 0 or self.ends[index] < high - 1e-8:
            if details is not None:
                gap_start = max(low, self.ends[index]) if index >= 0 else low
                gap_end = min(high, self.starts[index + 1]) if index + 1 < len(self.starts) else high
                details.update(coverage_reason='missing_beams',
                               first_missing_angles_deg=[round(math.degrees(a), 1)
                                                         for a in (gap_start, gap_end)])
            return False
        visible = self.before_first_returns(points, low, high, farthest)
        if not visible and details is not None:
            details['coverage_reason'] = 'behind_first_return'
        return visible

    def before_first_returns(self, polygon, low, high, farthest):
        start = self.known_angles.searchsorted(low - 1e-8)
        stop = self.known_angles.searchsorted(high + 1e-8, side='right')
        rays = slice(start, stop)
        ranges = self.clear_distance[rays]
        potentially_shadowed = ranges < farthest
        if not potentially_shadowed.any():
            return True
        ranges = ranges[potentially_shadowed]
        cosine = self.ray_cosine[rays][potentially_shadowed]
        sine = self.ray_sine[rays][potentially_shadowed]
        far_edge = np.full_like(ranges, np.inf)
        previous = polygon[-1]
        # The clipped footprint is clockwise. Intersect its far edges
        # with the rays that report a return before the polygon's farthest point.
        for point in polygon:
            dx, dy = point[0] - previous[0], point[1] - previous[1]
            denominator = dx*sine - dy*cosine
            upper_bound = denominator > 1e-10
            far_edge[upper_bound] = np.minimum(
                far_edge[upper_bound], (dx*previous[1] - dy*previous[0]) / denominator[upper_bound],
            )
            previous = point
        return bool(np.all(far_edge <= ranges + 1e-6))


def outside_edge(polygon, axis, boundary, sign):
    """Clip a convex body to the side of an initial footprint edge."""
    result = []
    previous = polygon[-1]
    previous_distance = sign * (previous[axis] - boundary)
    for vertex in polygon:
        distance = sign * (vertex[axis] - boundary)
        if (distance > 1e-9) != (previous_distance > 1e-9):
            fraction = previous_distance / (previous_distance - distance)
            result.append(tuple(a + fraction*(b - a) for a, b in zip(previous, vertex)))
        if distance > 1e-9:
            result.append(vertex)
        previous, previous_distance = vertex, distance
    return result


def footprint_observed(coverage, px, py, cosine, sine, cfg, *, details=None):
    front = cfg.car_front + cfg.guard_margin
    rear = cfg.car_rear + cfg.guard_margin
    half_width = cfg.car_half_width + cfg.guard_margin
    footprint = [
        (px + cosine*x - sine*y, py + sine*x + cosine*y)
        for x, y in ((front, half_width), (front, -half_width),
                     (-rear, -half_width), (-rear, half_width))
    ]
    # The starting body is already occupied. Require coverage of the new
    # front, side and rear sweep outside that padded starting footprint.
    for side, axis, limit, sign, distance in (
        ('front', 0, front, 1, front - cfg.lidar_offset),
        ('rear', 0, -rear, -1, rear + cfg.lidar_offset),
        ('left', 1, half_width, 1, half_width), ('right', 1, -half_width, -1, half_width),
    ):
        fragment = outside_edge(footprint, axis, limit, sign)
        if fragment and not coverage.covers(fragment, cfg.lidar_offset, distance, details=details):
            if details is not None:
                details['footprint_side'] = side
            return False
    return True
