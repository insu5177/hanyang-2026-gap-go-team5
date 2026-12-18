"""Image-space BEV and yellow-tape detection for the recorded FLIR course."""

import time

import cv2
import numpy as np

from .corner_path import center_curve

try:
    from ._tape_native import ridges as _native_ridges
except ImportError:
    _native_ridges = None

SIZE = (960, 600)
SOURCE = np.float32([[350, 345], [610, 345], [838, 510], [122, 510]])
DESTINATION = np.float32([[217, 0], [743, 0], [743, 599], [217, 599]])
HOMOGRAPHY = cv2.getPerspectiveTransform(SOURCE, DESTINATION)

# Exclude parts of the camera image occupied by the vehicle.
_road = np.full(SIZE[::-1], 255, np.uint8)
cv2.fillConvexPoly(_road, np.int32([[454, 396], [506, 396],
                                   [636, 510], [324, 510],
                                   [324, 599], [636, 599]]), 0)
_ROAD_BEV = cv2.warpPerspective(_road, HOMOGRAPHY, SIZE, flags=cv2.INTER_NEAREST)
WIDE_SIZE = (1440, 600)
_WIDE_OFFSET = (WIDE_SIZE[0] - SIZE[0]) // 2
_WIDE_HOMOGRAPHY = np.array([[1, 0, _WIDE_OFFSET], [0, 1, 0], [0, 0, 1]]) @ HOMOGRAPHY
_WIDE_ROAD = cv2.warpPerspective(_road, _WIDE_HOMOGRAPHY, WIDE_SIZE, flags=cv2.INTER_NEAREST)
_WIDE_VALID = cv2.warpPerspective(np.full(SIZE[::-1], 255, np.uint8),
                                 _WIDE_HOMOGRAPHY, WIDE_SIZE, flags=cv2.INTER_NEAREST)
_OPEN = np.ones((3, 3), np.uint8)
_PATH_CLOSE = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))
_TAPE_CLOSE = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (29, 29))


def _tape_filters():
    size = 41
    center = size // 2
    for angle in np.arange(0, np.pi, np.pi / 8):
        along = np.array([np.cos(angle), np.sin(angle)])
        across = np.array([-along[1], along[0]])
        middle = np.zeros((size, size), np.float32)
        start = np.rint(center - 8 * along).astype(int)
        end = np.rint(center + 8 * along).astype(int)
        cv2.line(middle, tuple(start), tuple(end), 1.0)
        middle /= middle.sum()
        kernels = []
        for offset in (-14, 14):
            kernel = np.zeros((size, size), np.float32)
            start = np.rint(center + offset * across - 8 * along).astype(int)
            end = np.rint(center + offset * across + 8 * along).astype(int)
            cv2.line(kernel, tuple(start), tuple(end), -1.0)
            kernel /= -kernel.sum()
            kernels.append(kernel + middle)
        yield kernels


_TAPE_FILTERS = tuple(_tape_filters())


# Each kernel contains two uniform, thin lines. Sum only those samples;
# a dense 41x41 convolution needlessly uses a full-image FFT.
_TAPE_GROUPS = tuple(tuple(
    tuple((float(value), tuple((int(y), int(x)) for y, x in zip(*np.nonzero(kernel == value))))
          for value in np.unique(kernel) if value != 0)
    for kernel in pair) for pair in _TAPE_FILTERS)


def _line_total(padded, shape, offsets):
    """Sum evenly spaced line samples with a logarithmic number of additions."""
    points = np.asarray(offsets)
    steps = np.diff(points, axis=0)
    if len(steps) == 0 or not np.all(steps == steps[0]):
        return None
    # Reverse descending diagonals so both array strides are handled by slicing.
    dy, dx = map(int, steps[0])
    height, width = shape
    def sample(index):
        y, x = offsets[index]
        return padded[y:y + height, x:x + width]
    # Cache line blocks on the padded image; intermediate sums remain int16.
    def block(length):
        if length == 1:
            return padded
        half = length // 2
        source = block(half)
        sy, sx = half * dy, half * dx
        h, w = source.shape
        return cv2.add(source[max(0, -sy):h-max(0, sy), max(0, -sx):w-max(0, sx)],
                       source[max(0, sy):h-max(0, -sy), max(0, sx):w-max(0, -sx)])
    count = len(offsets)
    power = 1 << (count.bit_length() - 1)
    summed = block(power)
    y, x = points[:power].min(axis=0)
    total = summed[y:y + height, x:x + width].copy()
    for index in range(power, count):
        cv2.add(total, sample(index), dst=total)
    return total


def _tape_response(padded, shape, groups, cache=None):
    height, width = shape
    response = np.zeros(shape, np.float32)
    for weight, offsets in groups:
        total = cache.get(offsets) if cache is not None else None
        if total is None:
            total = _line_total(padded, shape, offsets)
            if total is None:
                total = np.zeros(shape, padded.dtype)
                for y, x in offsets:
                    cv2.add(total, padded[y:y + height, x:x + width], dst=total)
            if cache is not None and weight > 0:
                cache[offsets] = total
        response += np.multiply(total, weight, dtype=np.float32)
    return response


def _profile(timing, name, started):
    if timing is not None:
        timing.record(name, (time.perf_counter() - started) * 1000)
    return time.perf_counter()


def warp_corner(frame):
    return cv2.warpPerspective(frame, HOMOGRAPHY, SIZE)


def _detect_tape(bev, road_mask, recover_dim=True, timing=None):
    started = time.perf_counter()
    hsv = cv2.cvtColor(bev, cv2.COLOR_BGR2HSV)
    strong = cv2.inRange(hsv, (17, 32, 26), (45, 255, 255))
    strong = cv2.bitwise_and(strong, road_mask)
    strong = cv2.morphologyEx(strong, cv2.MORPH_OPEN, _OPEN)
    path_mask = cv2.morphologyEx(strong, cv2.MORPH_CLOSE, _PATH_CLOSE)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(path_mask)
    components = [
        index for index in range(1, count)
        if stats[index, cv2.CC_STAT_AREA] >= 150
        and max(stats[index, cv2.CC_STAT_WIDTH], stats[index, cv2.CC_STAT_HEIGHT]) >= 45
    ]

    started = _profile(timing, 'tape_mask', started)
    if not recover_dim:
        return None, labels, components, None, None, strong

    # Compare yellow strength along each strip with the floor on both sides.
    blue, green, red = cv2.split(bev.astype(np.int16))
    # Twice the excess is integral; 17 samples fit safely in signed int16.
    yellow_excess = red + green - 2 * blue
    value = hsv[:, :, 2]
    weak = np.uint8(
        (value >= 19) & (value <= 110)
        & (green >= red * 0.82) & (red >= green * 0.73)
    ) * 255
    ridges = np.zeros(weak.shape, dtype=bool)
    padded = cv2.copyMakeBorder(yellow_excess, 20, 20, 20, 20, cv2.BORDER_REFLECT_101)
    # Native candidate gathers regressed on the live camera workload.
    # Keep the vectorized implementation as the production path.
    cache = {}
    for left, right in _TAPE_GROUPS:
        ridges |= (_tape_response(padded, weak.shape, left, cache) >= 7.0) & (
            _tape_response(padded, weak.shape, right, cache) >= 7.0
        )
    started = _profile(timing, 'tape_ridges', started)
    weak[~ridges] = 0
    weak = cv2.morphologyEx(weak, cv2.MORPH_OPEN, _OPEN)
    tape = np.isin(labels, components)
    weak[tape] = 255
    strips = cv2.morphologyEx(weak, cv2.MORPH_CLOSE, _TAPE_CLOSE)
    strips = cv2.bitwise_and(strips, road_mask)

    # Connect faint tape to regions with confident yellow evidence.
    n_strips, strip_labels = cv2.connectedComponents(strips)
    supported = np.bincount(strip_labels[tape], minlength=n_strips) >= 40
    supported[0] = False
    tape |= supported[strip_labels]
    _profile(timing, 'tape_connect', started)
    return tape, labels, components, strip_labels, supported, strong


def warp_wide_corner(frame):
    return cv2.warpPerspective(frame, _WIDE_HOMOGRAPHY, WIDE_SIZE)


def _draw_tape(bev, tape):
    """Show narrow tape boundaries without obscuring the camera image."""
    mask = tape.astype(np.uint8)
    # Broad yellow objects should not draw a stripe along their silhouette.
    distance = cv2.distanceTransform(mask, cv2.DIST_L2, 5)
    thick = np.uint8(distance > 16)
    broad = cv2.dilate(thick, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (33, 33)))
    mask[broad != 0] = 0

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    overlay = bev.copy()
    for contour in contours:
        _, (width, height), _ = cv2.minAreaRect(contour)
        length, thickness = max(width, height), min(width, height)
        area = cv2.contourArea(contour)
        if length >= 35 and area >= 90 and (area >= 500 or length >= 2.5 * thickness):
            cv2.drawContours(overlay, [contour], -1, (0, 215, 255), 2, cv2.LINE_AA)
    return overlay


def detect_wide_corner(wide_bev, tracker=None, stamp=None, draw=True,
                       timing=None, strong_first=True, corner_geometry=True):
    """Detect side tape and publish center points in the 960×600 driving coordinates."""
    if corner_geometry:
        started = time.perf_counter()
        _, boundary_labels, boundary_components, _, _, strong = _detect_tape(
            wide_bev, _WIDE_ROAD, recover_dim=False,
        )
        curve = []
        for y in (574, 559, 544, 529, 514, 499):
            positions = sorted(_row_positions(boundary_labels, boundary_components, y).values())
            pairs = [(left, right) for left, right in zip(positions, positions[1:])
                     if left < WIDE_SIZE[0] // 2 < right and 180 <= right - left <= 750]
            if not pairs:
                continue
            left, right = min(pairs, key=lambda pair: abs(sum(pair) / 2 - WIDE_SIZE[0] / 2))
            tape = cv2.morphologyEx(strong, cv2.MORPH_CLOSE, _PATH_CLOSE)
            candidate, evidence = center_curve(tape, _WIDE_VALID, (left, y), (right, y))
            if candidate:
                array = np.asarray(candidate, dtype=float)
                delta = array[-1] - array[0]
                forward = -delta[1]
                heading = abs(np.arctan2(delta[0], forward))
                length = np.linalg.norm(np.diff(array, axis=0), axis=1).sum()
                full_delta = np.asarray(evidence['full_delta'])
                full_heading = abs(np.arctan2(full_delta[0], -full_delta[1]))
                local_bend = (forward >= 60 and abs(delta[0]) >= 80
                              and length >= 160 and heading >= np.deg2rad(25))
                visible_bend = (-full_delta[1] >= 60 and abs(full_delta[0]) >= 120
                                and evidence['full_length'] >= 160
                                and full_heading >= np.deg2rad(25))
                if length >= 160 and (local_bend or visible_bend):
                    curve = [(x - _WIDE_OFFSET, cy) for x, cy in candidate]
            break
        _profile(timing, 'corner_geometry', started)
        if curve:
            if tracker is not None:
                # A bent path has no row-width reference for the old estimator.
                tracker.last_stamp = None
                tracker.outer_pair = tracker.directional = False
            if not draw:
                return None, curve, 'CORNER_PATH', 0
            overlay = wide_bev.copy()
            shifted = [(x + _WIDE_OFFSET, y) for x, y in curve]
            _draw_path(overlay, shifted, 'CORNER_PATH', True)
            return overlay, curve, 'CORNER_PATH', int(np.count_nonzero(strong))
    driving_slice = slice(_WIDE_OFFSET, _WIDE_OFFSET + SIZE[0])
    prior_stamp = tracker.last_stamp if tracker is not None else None
    _, centers, status, _ = detect_corner(wide_bev[:, driving_slice], tracker, stamp, draw=False, timing=timing, strong_first=strong_first)
    if not draw and status == 'BOTH_LANES':
        return None, centers, status, 0
    tape, labels, components, _, _, strong = _detect_tape(wide_bev, _WIDE_ROAD, recover_dim=draw, timing=timing)
    if status != 'BOTH_LANES':
        pair = _find_center_segment(labels, components)
        outer_rows = sum(lx < driving_slice.start or rx >= driving_slice.stop for _, lx, rx in pair)
        if len(pair) >= 6 and outer_rows >= 2:
            local_pair = [(y, lx - _WIDE_OFFSET, rx - _WIDE_OFFSET) for y, lx, rx in pair]
            observed = [((lx + rx) // 2, y) for y, lx, rx in local_pair]
            target_x, _ = CornerWidthTracker._target(local_pair)
            has_recent_target = (
                tracker is not None and tracker.stamp is not None
                and 0 <= stamp - tracker.stamp <= tracker.max_age
            )
            if (all(45 <= x <= SIZE[0] - 45 for x, _ in observed)
                    and (not has_recent_target or abs(target_x - tracker.target[0]) <= 55)):
                centers, status = observed, 'BOTH_LANES'
                if tracker is not None:
                    tracker.observe(local_pair, stamp)
                    tracker.outer_pair = True
    if not centers and tracker is not None:
        pair = _find_center_segment(labels, components, strong)
        local_pair = [(y, lx - _WIDE_OFFSET, rx - _WIDE_OFFSET) for y, lx, rx in pair]
        centers = tracker.confirm_near_pair(local_pair, prior_stamp, stamp)
        if centers:
            status = 'SHORT_PATH'
    if not draw:
        return None, centers, status, 0
    overlay = _draw_tape(wide_bev, tape)
    shifted_centers = [(x + _WIDE_OFFSET, y) for x, y in centers]
    _draw_path(overlay, shifted_centers, status, bool(np.any(tape)))
    return overlay, centers, status, int(np.count_nonzero(tape))


def strong_path_covers_target(pair):
    """Require a long current pair with a target sample within 75 px of y=350."""
    return (len(pair) >= 12 and min(abs(y - 350) for y, _, _ in pair) <= 75
            and max(y for y, _, _ in pair) >= 500)


def detect_corner(bev, tracker=None, stamp=None, draw=True, timing=None,
                  strong_first=True, corner_geometry=True):
    """Detect the boundaries and optionally bridge a short loss of one side."""
    if not draw and strong_first:
        started = time.perf_counter()
        _, labels, components, _, _, strong = _detect_tape(bev, _ROAD_BEV, recover_dim=False)
        best = _find_center_segment(labels, components)
        # Use current two-sided evidence only when it spans the steering target
        # (or a nearby sample used by steering) and the near field.
        # Short/dim paths still use the full recovery below.
        if strong_path_covers_target(best):
            centers = [((lx + rx) // 2, y) for y, lx, rx in best]
            if tracker is not None:
                tracker.outer_pair = False
                tracker.observe(best, stamp)
            _profile(timing, 'strong_path', started)
            return None, centers, 'BOTH_LANES', 0
        _profile(timing, 'strong_retry', started)
    tape, labels, components, strip_labels, supported, strong = _detect_tape(bev, _ROAD_BEV, timing=timing)
    best = _find_center_segment(labels, components)
    # Dim pixels may extend a boundary only when each side is supported by
    # the original yellow mask at several distinct row samples.
    recovered = np.flatnonzero(supported)
    extra = _find_center_segment(strip_labels, recovered, strong)
    if len(extra) > len(best):
        reference = {y: (lx, rx) for y, lx, rx in best}
        overlaps = [
            max(abs(lx - reference[y][0]), abs(rx - reference[y][1]))
            for y, lx, rx in extra if y in reference
        ]
        if len(best) < 6 or (len(overlaps) >= 4 and max(overlaps) <= 35):
            best = extra

    centers = [((lx + rx) // 2, y) for y, lx, rx in best] if len(best) >= 6 else []
    status = 'BOTH_LANES' if centers else 'NO_LANE'
    if tracker is not None:
        tracker.outer_pair = False
        if centers:
            tracker.observe(best, stamp)
        else:
            centers = tracker.directional_pair(strip_labels, recovered, strong, stamp)
            if centers:
                status = 'BOTH_LANES'
            else:
                centers = tracker.estimate(labels, components, stamp)
                if centers:
                    status = 'ESTIMATED'
    if not draw:
        return None, centers, status, 0
    overlay = _draw_tape(bev, tape)
    _draw_path(overlay, centers, status, bool(components))
    return overlay, centers, status, int(np.count_nonzero(tape))


def _draw_path(overlay, centers, status, has_tape):
    color = (0, 165, 255) if status in ('ESTIMATED', 'SHORT_PATH') else (0, 255, 0)
    if centers:
        cv2.polylines(overlay, [np.int32(centers)], False, color, 3, cv2.LINE_AA)
    label = status.replace('_', ' ') if centers else 'TAPE ONLY' if has_tape else 'NO TAPE'
    cv2.putText(overlay, label, (15, 36), cv2.FONT_HERSHEY_SIMPLEX,
                0.9, color if centers else (235, 235, 235), 2)


def _row_positions(labels, components, y):
    row = labels[y]
    positions = {}
    for label in components:
        xs = np.flatnonzero(row == label)
        if xs.size and xs[-1] - xs[0] <= 55:
            positions[label] = int(np.median(xs))
    return positions


class CornerWidthTracker:
    """Use a recent paired width only while a current boundary can be matched."""

    def __init__(self, max_age=0.6):
        self.max_age = max_age
        self.stamp = None
        self.reference = []
        self.tracked = []
        self.last_stamp = None
        self.target = None
        self.directional = False
        self.outer_pair = False

    def observe(self, segment, stamp):
        self.directional = False
        self.stamp = self.last_stamp = stamp
        self.reference = self.tracked = segment
        self.target = self._target(segment)

    @staticmethod
    def _target(segment):
        y, left, right = min(segment, key=lambda row: abs(row[0] - 350))
        return (left + right) // 2, y

    def confirm_near_pair(self, segment, prior_stamp, stamp):
        """Keep a short path only when both nearby boundaries are visible now."""
        if (prior_stamp is None or len(segment) != 5 or segment[0][0] < 544
                or segment[0][0] - segment[-1][0] < 60
                or not 0 < stamp - prior_stamp <= 0.12
                or stamp - self.stamp > 0.8):
            return []

        previous = {y: (left, right) for y, left, right in self.tracked}
        matched = [
            (left, right, *previous[y])
            for y, left, right in segment if y in previous
        ]
        consistent_rows = sum(
            abs(left + right - prev_left - prev_right) <= 70
            and 0.75 * (prev_right - prev_left) <= right - left <= 1.25 * (prev_right - prev_left)
            for left, right, prev_left, prev_right in matched
        )
        if consistent_rows < 3:
            return []
        if any(not (0 <= left < SIZE[0] // 2 < right < SIZE[0]) for _, left, right in segment):
            return []

        self.last_stamp = stamp
        self.tracked = segment
        self.target = self._target(segment)
        return [((left + right) // 2, y) for y, left, right in segment]

    def directional_pair(self, labels, components, strong, stamp):
        """Pair observed pixels across the previous centerline's local normal."""
        self.directional = False
        if (self.last_stamp is None or not 0 < stamp - self.last_stamp <= 0.22
                or stamp - self.stamp > self.max_age):
            return []

        reference = np.array(self.tracked, dtype=float)
        ys, left, right = reference.T
        xs = (left + right) / 2
        slopes = np.gradient(xs, ys)
        allowed = np.zeros(int(labels.max()) + 1, dtype=bool)
        allowed[components] = True
        candidates = []
        for y, x, width, slope in zip(ys, xs, right - left, slopes):
            if abs(slope) < 0.2:
                continue
            # Limit rotation when the previous centerline had a noisy local tangent.
            slope = np.clip(slope, -0.9, 0.9)
            nx = 1 / np.hypot(1, slope)
            ny = -slope * nx
            half_width = width * nx / 2
            sides = []
            for sign in (-1, 1):
                offsets = sign * np.arange(max(35, half_width - 70), half_width + 75, 3)
                xx = np.rint(x + offsets * nx).astype(int)
                yy = np.rint(y + offsets * ny).astype(int)
                inside = (xx >= 0) & (xx < SIZE[0]) & (yy >= 0) & (yy < SIZE[1])
                xx, yy, offsets = xx[inside], yy[inside], offsets[inside]
                ids = labels[yy, xx]
                hits = np.flatnonzero(allowed[ids])
                if not hits.size:
                    break
                i = hits[np.argmin(np.abs(np.abs(offsets[hits]) - half_width))]
                sides.append((xx[i], yy[i], offsets[i], ids[i], bool(strong[yy[i], xx[i]])))
            if len(sides) != 2 or sides[0][3] == sides[1][3]:
                continue
            a, b = sides
            if not 0.75 * width * nx <= b[2] - a[2] <= 1.25 * width * nx:
                continue
            cx, cy = (a[0] + b[0]) // 2, (a[1] + b[1]) // 2
            candidates.append((int(cx), int(cy), a[3], b[3], a[4], b[4]))

        segment = []
        best = []
        for point in candidates:
            if segment:
                px, py, pl, pr, *_ = segment[-1]
                if point[2:4] != (pl, pr) or not 0 < py - point[1] <= 38 or abs(px - point[0]) > 65:
                    segment = []
            segment.append(point)
            if (len(segment) > len(best) and len(segment) >= 5 and segment[0][1] >= 415
                    and sum(p[4] for p in segment) >= 2 and sum(p[5] for p in segment) >= 2):
                best = segment.copy()
        centers = [(x, y) for x, y, *_ in best]
        if not centers:
            return []
        tx, ty = min(centers, key=lambda point: abs(point[1] - 350))
        if abs(tx - self.target[0]) > 32 or abs(ty - self.target[1]) > 75:
            return []
        # Preserve the most recent row-based width measurement for one-side recovery.
        self.last_stamp = stamp
        self.target = tx, ty
        self.directional = True
        return centers

    def estimate(self, labels, components, stamp):
        if (self.last_stamp is None or stamp <= self.last_stamp
                or stamp - self.stamp > self.max_age or stamp - self.last_stamp > 0.22):
            self.last_stamp = None
            return []

        predictions = {y: (lx, rx) for y, lx, rx in self.tracked}
        candidates = {}
        for y, left, right in self.reference:
            expected = predictions.get(y, (left, right))
            width = right - left
            for label, x in _row_positions(labels, components, y).items():
                for side, previous_x in enumerate(expected):
                    error = abs(x - previous_x)
                    if error > 48:
                        continue
                    lx, rx = (x, x + width) if side == 0 else (x - width, x)
                    if 45 <= (lx + rx) / 2 <= SIZE[0] - 45:
                        candidates.setdefault((label, side), []).append((y, lx, rx, error))

        paths = []
        for observations in candidates.values():
            segment = []
            for row in observations:
                y, lx, rx, _ = row
                if segment:
                    py, pl, pr, _ = segment[-1]
                    if py - y > 30 or max(abs(lx - pl), abs(rx - pr)) > 65:
                        segment = []
                segment.append(row)
                if len(segment) < 5 or segment[0][0] < 424:
                    continue
                points = [item[:3] for item in segment]
                tx, ty = self._target(points)
                if abs(tx - self.target[0]) <= 32 and abs(ty - self.target[1]) <= 75:
                    score = len(segment) - np.mean([item[3] for item in segment]) / 12
                    paths.append((score, tx, ty, points))

        if not paths:
            self.last_stamp = None
            return []
        paths.sort(key=lambda path: path[0], reverse=True)
        score, tx, ty, chosen = paths[0]
        if any(score - alt_score < 1.5 and abs(alt_x - tx) > 35
               for alt_score, alt_x, _, _ in paths[1:]):
            self.last_stamp = None
            return []
        self.target = (tx, ty)
        self.tracked = chosen
        self.last_stamp = stamp
        return [((left + right) // 2, y) for y, left, right in chosen]


def _find_center_segment(labels, components, strong=None):
    # Sample only observed tape and stop where row intersections become
    # ambiguous, such as a boundary running almost horizontally across the BEV.
    tracks = {}
    for y in range(574, 144, -15):
        positions = _row_positions(labels, components, y)
        ordered = sorted(positions, key=positions.get)
        for left, right in zip(ordered, ordered[1:]):
            lx, rx = positions[left], positions[right]
            if 180 <= rx - lx <= 750:
                tracks.setdefault((left, right), []).append((y, lx, rx))

    best = []
    for samples in tracks.values():
        segment = []
        for y, lx, rx in samples:
            if segment:
                py, pl, pr = segment[-1]
                if py - y > 30 or max(abs(lx - pl), abs(rx - pr)) > 75:
                    segment = []
            if not segment and (y < 424 or not lx < labels.shape[1] // 2 < rx):
                continue
            segment.append((y, lx, rx))
            widths = [right - left for _, left, right in segment]
            if len(segment) <= len(best) or max(widths) > 1.4 * min(widths):
                continue
            if strong is not None:
                support = [
                    sum(np.any(strong[point[0], max(0, point[side] - 12):point[side] + 13])
                        for point in segment)
                    for side in (1, 2)
                ]
                if min(support) < 3:
                    continue
            best = segment.copy()
    return best
