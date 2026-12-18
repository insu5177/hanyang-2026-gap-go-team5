"""Pure FTG decision logic for simulated LaserScan data.

No ROS node and no motor command; speed is a suggestion in m/s.
"""
import math
import numpy as np


def follow_gap(ranges, angle_min, angle_increment, range_min=0.05, range_max=10.0,
               *, near_speed=0.15, far_speed=0.30):
    """Return (suggested_speed_mps, suggested_steering_rad).

    Check obstacles across the supplied scan and choose a heading in the forward half.
    Unknown sectors remain blocked.
    """
    stop = (0.0, 0.0)
    if not math.isfinite(angle_min) or not math.isfinite(angle_increment):
        return stop
    if angle_increment <= 0 or not (0 <= range_min < range_max):
        return stop

    distances = np.asarray(ranges, dtype=float)
    if distances.ndim != 1 or distances.size == 0:
        return stop
    angles = angle_min + np.arange(distances.size) * angle_increment
    angles = (angles + math.pi) % (2 * math.pi) - math.pi
    order = np.argsort(angles, kind="stable")
    angles = angles[order]
    distances = distances[order]
    if not angles.size:
        return stop
    forward = np.abs(angles) <= math.pi / 2

    valid = np.isfinite(distances) & (distances >= max(0.05, range_min)) & (distances <= range_max)
    safe = np.where(valid, np.minimum(distances, 10.0), 0.0)

    # Repair short dropouts using both neighboring measured distances.
    missing = safe == 0
    edges = np.diff(np.r_[False, missing, False].astype(np.int8))
    max_dropout = max(1, int(math.radians(0.75) / angle_increment))
    for start, end in zip(np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)):
        if start == 0 or end == safe.size or end - start > max_dropout:
            continue
        left, right = safe[start - 1], safe[end]
        if abs(left - right) <= 0.20:
            safe[start:end] = min(left, right)

    # Proceed slowly with small blind patches if both sides and center have coverage.
    front = np.abs(angles) <= math.radians(10)
    observed = safe[front] > 0.0
    if not observed.size or np.mean(observed) < 0.80:
        return stop
    incomplete = not np.all(observed)
    if incomplete:
        front_angles = np.rad2deg(angles[front])
        for low, high in ((-10, -3), (-3, 3), (3, 10)):
            sector = observed[(front_angles >= low) & (front_angles <= high)]
            if not sector.size or np.mean(sector) < 0.50:
                return stop
        edges = np.flatnonzero(np.diff(np.r_[False, ~observed, False].astype(np.int8)))
        max_blind = max(edges[1::2] - edges[::2])
        if max_blind * angle_increment > math.radians(3.5):
            return stop
    front_dist = float(np.min(safe[front][observed]))
    if front_dist < 0.65:
        return stop

    free = safe.copy()
    # Discourage aiming directly past the closest obstacle.
    detected = np.flatnonzero(forward & (safe > 0) & (safe < 3.0))
    if detected.size:
        closest = int(detected[np.argmin(safe[detected])])
        half_angle = math.atan2(0.30, float(safe[closest]))
        free[np.abs(angles - angles[closest]) <= half_angle] = 0.0

    # Close flank returns can overlap the forward turn corridor.
    for index in np.flatnonzero(~forward & (safe > 0) & (safe < 0.65)):
        half_angle = math.atan2(0.30, float(safe[index]))
        free[np.abs(angles - angles[index]) <= half_angle] = 0.0

    # A gap is a contiguous sector whose readings are at least 0.8 m.
    mask = forward & (free >= 0.80)
    edges = np.diff(np.r_[False, mask, False].astype(np.int8))
    starts = np.flatnonzero(edges == 1)
    ends = np.flatnonzero(edges == -1)
    if starts.size == 0:
        return stop
    index = int(np.argmax(ends - starts))
    start, end = int(starts[index]), int(ends[index])
    if (end - start) * angle_increment < math.radians(15):
        return stop

    target = (start + end - 1) // 2
    steering = float(np.clip(angles[target], -math.radians(20), math.radians(20)))
    clearance = float(np.clip((front_dist - 1.20) / 1.20, 0.0, 1.0))
    if incomplete:
        clearance *= 0.5
    turn = abs(steering) / math.radians(20)
    speed = near_speed + (far_speed - near_speed) * clearance * (1.0 - 0.5 * turn)
    return speed, steering
