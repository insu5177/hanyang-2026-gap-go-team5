"""Center curves between two independently observed, current tape boundaries.

Distance-field contours follow bends without horizontal row intersections.
Unsupported seeds fail closed; previous paths are never used as new evidence.
"""

import cv2
import numpy as np


def center_curve(tape, valid, left_seed, right_seed, scale=4):
    """Return a near-to-far canvas-pixel curve and rejection diagnostics.

    The nearest points on the two boundaries must bracket the center locally.
    At a sharp bend their normals can be slightly less than perpendicular;
    reject normals with cosine >= .3 to exclude same-side boundary extensions.
    """
    if tape.ndim != 2 or valid.shape != tape.shape:
        raise ValueError('Tape and valid masks must have the same 2D shape')
    height, width = tape.shape
    size = (width // scale, height // scale)
    small = np.uint8(cv2.resize(tape, size, interpolation=cv2.INTER_AREA) > 32)
    _, labels = cv2.connectedComponents(small)

    def seed_label(point):
        x, y = int(point[0] / scale), int(point[1] / scale)
        if not (0 <= x < size[0] and 0 <= y < size[1]):
            return 0
        patch = labels[max(0, y - 2):min(size[1], y + 3),
                       max(0, x - 3):min(size[0], x + 4)]
        ids = patch[patch > 0]
        return int(np.bincount(ids).argmax()) if len(ids) else 0

    left_id, right_id = seed_label(left_seed), seed_label(right_seed)
    if not left_id or not right_id or left_id == right_id:
        return [], {'reason': 'missing pair', 'ids': (left_id, right_id)}

    # Close each observed component separately. Closing the combined mask can
    # bridge two unrelated boundaries through floor noise and erase their IDs.
    kernel = np.ones((5, 5), np.uint8)
    left = cv2.morphologyEx(np.uint8(labels == left_id), cv2.MORPH_CLOSE, kernel)
    right = cv2.morphologyEx(np.uint8(labels == right_id), cv2.MORPH_CLOSE, kernel)
    if np.any(left & right):
        return [], {'reason': 'overlapping boundaries', 'ids': (left_id, right_id)}

    def distance(boundary):
        mask = np.uint8(boundary == 0)
        dist, nearest = cv2.distanceTransformWithLabels(
            mask, cv2.DIST_L2, 5, labelType=cv2.DIST_LABEL_PIXEL,
        )
        ys, xs = np.nonzero(mask == 0)
        x_lookup = np.zeros(len(ys) + 1, np.float32)
        y_lookup = np.zeros_like(x_lookup)
        indices = nearest[ys, xs]
        x_lookup[indices], y_lookup[indices] = xs, ys
        return dist, x_lookup[nearest], y_lookup[nearest]

    d1, x1, y1 = distance(left)
    d2, x2, y2 = distance(right)
    ys, xs = np.indices(small.shape)
    dot = (x1 - xs) * (x2 - xs) + (y1 - ys) * (y2 - ys)
    cosine = dot / np.maximum(d1 * d2, 1)
    good = ((d1 > 3) & (d2 > 3) & (d1 < 110) & (d2 < 110)
            & (cosine < .3)
            & (cv2.resize(valid, size, interpolation=cv2.INTER_NEAREST) > 0))
    contours, _ = cv2.findContours(
        np.uint8(d1 < d2) * 255, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE,
    )
    segments = []
    for contour in contours:
        points = contour[:, 0, :]
        keep = good[points[:, 1], points[:, 0]]
        # Start at a rejection so a valid segment cannot wrap around the contour.
        rejected = np.flatnonzero(~keep)
        if len(rejected):
            shift = -int(rejected[0])
            points, keep = np.roll(points, shift, axis=0), np.roll(keep, shift)
        edges = np.diff(np.r_[False, keep, False].astype(np.int8))
        for start, end in zip(np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)):
            if end - start >= 10:
                segments.append(points[start:end])

    seed = np.array([(left_seed[0] + right_seed[0]) / 2 / scale,
                     left_seed[1] / scale])
    candidates = []
    for segment in segments:
        distances = np.linalg.norm(segment - seed, axis=1)
        index = int(distances.argmin())
        if distances[index] > 20:
            continue
        for route in (segment[index:], segment[:index + 1][::-1]):
            if len(route) < 10 or route[min(15, len(route) - 1), 1] > seed[1] - 2:
                continue
            candidates.append(route)
    if not candidates:
        return [], {'reason': 'no supported forward center',
                    'segments': [len(segment) for segment in segments]}
    route = max(candidates, key=len)
    # Only the local 240-pixel horizon is used for steering. Resampling that
    # horizon prevents contour pixel density and remote fragments from changing
    # the point count or the endpoint used to classify the visible bend.
    dense = route.astype(np.float64) * scale
    arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(dense, axis=0), axis=1))]
    end = min(240., float(arc[-1]))
    samples = np.unique(np.r_[np.arange(0., end, 12.), end])
    points = np.column_stack([np.interp(samples, arc, dense[:, axis])
                              for axis in (0, 1)])
    points = np.rint(points).astype(int)
    return [tuple(map(int, point)) for point in points], {
        'reason': 'ok', 'ids': (left_id, right_id), 'points': len(points),
        'full_delta': (dense[-1] - dense[0]).tolist(),
        'full_length': float(arc[-1]),
    }
