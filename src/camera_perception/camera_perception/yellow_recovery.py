"""Staged yellow detection in pixel BEV coordinates (no metric calibration)."""
from dataclasses import dataclass
import math

import cv2
import numpy as np


@dataclass
class RecoveryResult:
    centers: list
    mode: str
    threshold: int | None
    mask: np.ndarray
    evidence: str = 'none'
    speed_scale: float = 0.


def yellow_mask(frame, value):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    return cv2.inRange(hsv, (18, 50, value), (36, 255, 255))


def clean_mask(frame, mask, dim=False, contrast=None):
    """Remove broad interiors and, for dim recovery, require local yellow contrast.

    All sizes are BEV pixels, intentionally not described as tape width in metres.
    """
    if not cv2.countNonZero(mask):
        return mask.copy()
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    radius = 16
    distance = cv2.distanceTransform(mask, cv2.DIST_L2, 5)
    broad = np.uint8(distance > radius)
    if cv2.countNonZero(broad):
        broad = cv2.dilate(broad, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (33, 33)))
        mask[broad != 0] = 0
    if dim:
        if contrast is None:
            contrast = yellow_contrast(frame)
        mask[~contrast] = 0
    return mask


def yellow_contrast(frame, candidates=None):
    # Opening with radius16 depends on a radius32 neighbourhood. Restrict work
    # to candidate columns with this halo, preserving exact full-image results.
    width = frame.shape[1]
    if candidates is None:
        groups = [(0, width - 1)]
    else:
        columns = np.flatnonzero(np.any(candidates > 0, axis=0))
        groups = []
        if len(columns):
            groups = [(int(g[0]), int(g[-1])) for g in
                      np.split(columns, np.flatnonzero(np.diff(columns) > 65) + 1)]
    result = np.zeros(frame.shape[:2], dtype=bool)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (33, 33))
    for first, last in groups:
        left, right = max(0, first - 32), min(width, last + 33)
        b, g, r = cv2.split(frame[:, left:right].astype(np.int16))
        excess = (r + g - 2 * b + 512).astype(np.uint16)
        background = cv2.morphologyEx(excess, cv2.MORPH_OPEN, kernel)
        contrast = excess - background >= 4
        result[:, first:last + 1] = contrast[:, first-left:last-left + 1]
    return result


def fit_boundary(mask, base):
    """Same ten sliding windows as the existing generic lane detector."""
    h, w = mask.shape
    ys, xs = mask.nonzero()
    margin = max(25, int(w * .07))
    points = []
    current = base
    for window in range(10):
        low, high = h - (window + 1) * (h // 10), h - window * (h // 10)
        hit = (ys >= low) & (ys < high) & (xs >= current - margin) & (xs < current + margin)
        if np.count_nonzero(hit) >= 8:
            current = float(np.median(xs[hit]))
            points.append((float(np.median(ys[hit])), current))
    if len(points) < 5:
        return None
    y, x = np.array(points).T
    return np.polyfit(y, x, 2)


def boundary_support(mask, fit):
    h, w = mask.shape
    rows = []
    for y in range(h - 25, int(h * .25), -15):
        x = int(round(np.polyval(fit, y)))
        low, high = max(0, x - 12), min(w, x + 13)
        if low < high and np.count_nonzero(mask[y, low:high]) >= 2:
            rows.append(y)
    return rows


def paired_path(mask):
    h, w = mask.shape
    histogram = np.sum(mask[h // 2:] > 0, axis=0)
    mid = w // 2
    fits = []
    for offset, hist in ((0, histogram[:mid]), (mid, histogram[mid:])):
        base = int(np.argmax(hist)) + offset
        fits.append(fit_boundary(mask, base) if histogram[base] > 5 else None)
    if any(fit is None for fit in fits):
        return [], fits
    # Do not mistake a polynomial through sparse floor speckles for a boundary.
    support = [boundary_support(mask, fit) for fit in fits]
    if any(len(rows) < 10 or max(rows) - min(rows) < 135 for rows in support):
        return [], fits
    ymin = max(min(rows) for rows in support)
    ymax = min(max(rows) for rows in support)
    points, widths = [], []
    for y in range(h - 25, int(h * .25), -15):
        if not ymin <= y <= ymax:
            continue
        left, right = (float(np.polyval(fit, y)) for fit in fits)
        width = right - left
        if .2 * w < width < .8 * w and 0 <= left < right < w:
            points.append(((left + right) / 2, y))
            widths.append(width)
    if len(points) < 10 or (max(widths) - min(widths)) / np.median(widths) > .35:
        return [], fits
    return points, fits


def trace_boundary(mask, expected):
    """Fit only current connected row runs close to an observed boundary."""
    h, w = mask.shape
    points = []
    for y in range(h - 25, int(h * .25), -15):
        xs = np.flatnonzero(np.any(mask[max(0, y - 2):y + 3] > 0, axis=0))
        if not len(xs):
            continue
        groups = np.split(xs, np.flatnonzero(np.diff(xs) > 1) + 1)
        candidates = [float(np.median(g)) for g in groups if 2 <= len(g) <= 40]
        reference = float(np.polyval(expected, y))
        candidates = [x for x in candidates if abs(x - reference) <= .08 * w]
        if not candidates:
            continue
        x = min(candidates, key=lambda x: abs(x - reference))
        if points and (points[-1][0] - y > 45 or abs(x - points[-1][1]) > .08 * w):
            break
        points.append((y, x))
    if len(points) < 6 or points[0][0] - points[-1][0] < 90:
        return None
    ys, xs = np.array(points).T
    fit = np.polyfit(ys, xs, 2)
    if np.max(abs(np.polyval(fit, ys) - xs)) > 12:
        return None
    return fit, int(ys.min()), int(ys.max())


def boundary_candidates(mask, hsv):
    """Find elongated, saturated current tape independently of an old search window."""
    connected = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    count, labels, stats, _ = cv2.connectedComponentsWithStats(connected)
    candidates = []
    for label in range(1, count):
        if stats[label, cv2.CC_STAT_AREA] < 100 or stats[label, cv2.CC_STAT_HEIGHT] < 120:
            continue
        pixels = (labels == label) & (mask > 0)
        if not np.any(pixels) or np.median(hsv[:, :, 1][pixels]) < 80:
            continue
        points = []
        for y in range(mask.shape[0] - 25, int(mask.shape[0] * .25), -15):
            xs = np.flatnonzero(pixels[y])
            if 2 <= len(xs) <= 40 and xs[-1] - xs[0] <= 40:
                points.append((y, float(np.median(xs))))
        if len(points) < 9:
            continue
        ys, xs = np.array(points).T
        if np.max(-np.diff(ys)) > 45 or ys.max() - ys.min() < 120:
            continue
        fit = np.polyfit(ys, xs, 2)
        if np.max(abs(np.polyval(fit, ys) - xs)) <= 12:
            candidates.append((fit, int(ys.min()), int(ys.max())))
    return candidates


def normal_centers(fit, ymin, ymax, side, width, shape):
    """Offset a current boundary along its normal in this approximate pixel BEV."""
    h, w = shape
    centers = []
    sign = 1 if side == 0 else -1
    for y in range(ymax, ymin - 1, -15):
        x = float(np.polyval(fit, y))
        slope = float(np.polyval(np.polyder(fit), y))
        norm = math.hypot(1., slope)
        cx = x + sign * width / (2 * norm)
        cy = y - sign * width * slope / (2 * norm)
        if 0 <= cx < w and 0 <= cy < h:
            centers.append((cx, cy))
    centers.sort(key=lambda p: p[1], reverse=True)
    if len(centers) < 6 or centers[0][1] - centers[-1][1] < 60:
        return []
    return centers


class YellowRecovery:
    """Use current tape first; bridge only a bounded short observation loss.

    Width is learned from paired observations in this pixel BEV. It is never
    represented as a calibrated distance. Predictions never renew observations.
    """
    prediction_age = .3
    width_age = 2.
    reacquisition_age = 6.

    def __init__(self):
        self.stamp = None
        self.target = None
        self.observed_stamp = None
        self.paired_stamp = None
        self.fits = None
        self.width_fit = None
        self.centers = []
        self.velocity = 0.
        self.shape = None
        self.normal_width = None
        self.pending = None

    def _accept(self, centers, fits, stamp, threshold, mask, evidence):
        target = min(centers, key=lambda p: abs(p[1] - 350.))[0]
        if self.observed_stamp is not None and self.target is not None:
            dt = stamp - self.observed_stamp
            if 0 < dt <= .3:
                if abs(target - self.target) > .15 * mask.shape[1]:
                    return None
                self.velocity = float(np.clip((target - self.target) / dt, -120., 120.))
            else:
                self.velocity = 0.
        self.target = target
        self.observed_stamp = stamp
        self.centers = centers
        self.fits = fits
        if evidence == 'paired':
            self.width_fit = fits[1] - fits[0]
            self.paired_stamp = stamp
            ys = np.array([y for _, y in centers])
            slope = (np.polyval(np.polyder(fits[0]), ys)
                     + np.polyval(np.polyder(fits[1]), ys)) / 2
            self.normal_width = float(np.median(
                (np.polyval(fits[1], ys) - np.polyval(fits[0], ys))
                / np.sqrt(1 + slope * slope)))
            self.pending = None
        mode = 'BOTH_LANES' if evidence == 'paired' else 'ESTIMATED'
        scale = 1. if threshold >= 60 else .65
        if evidence != 'paired':
            scale = min(scale, .35 if evidence == 'reacquired' else .5)
        # A curved observed path also receives a lower speed command.
        if abs(centers[0][0] - centers[-1][0]) > .12 * mask.shape[1]:
            scale = min(scale, .65)
        return RecoveryResult(centers, mode, threshold, mask, evidence, scale)

    def update(self, frame, stamp):
        h, w = frame.shape[:2]
        empty = np.zeros((h, w), np.uint8)
        if not math.isfinite(stamp) or (self.stamp is not None and stamp <= self.stamp):
            return RecoveryResult([], 'NO_LANE', None, empty)
        if self.shape is not None and self.shape != (h, w):
            self.__init__()
        self.shape = (h, w)
        # Long camera gaps invalidate all geometric tracking state.
        if self.stamp is not None and stamp - self.stamp > .3:
            self.fits = self.width_fit = None
            self.paired_stamp = self.observed_stamp = None
            self.target = None
            self.velocity = 0.
            self.normal_width = self.pending = None
        self.stamp = stamp
        masks = []
        rejected = False
        contrast = None
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        for value in (120, 60, 30, 20):
            raw_mask = cv2.inRange(hsv, (18, 50, value), (36, 255, 255))
            if value <= 30 and contrast is None and cv2.countNonZero(raw_mask):
                dark_candidates = cv2.inRange(hsv, (18, 50, 20), (36, 255, 255))
                contrast = yellow_contrast(frame, dark_candidates)
            mask = clean_mask(frame, raw_mask, dim=value <= 30, contrast=contrast)
            masks.append((value, mask))
            centers, fits = paired_path(mask)
            if centers:
                result = self._accept(centers, fits, stamp, value, mask, 'paired')
                if result is not None:
                    return result
                rejected = True
        # One current boundary may use a recent paired width; it cannot bootstrap
        # a track or refresh the lifetime of the width measurement.
        can_track = (self.fits is not None and self.paired_stamp is not None
                     and stamp - self.paired_stamp <= self.width_age
                     and self.observed_stamp is not None
                     and stamp - self.observed_stamp <= .3)
        if can_track and not rejected:
            for value, mask in masks:
                observed = [trace_boundary(mask, fit) for fit in self.fits]
                for side, observation in enumerate(observed):
                    if observation is None or observed[1 - side] is not None:
                        continue
                    fit, ymin, ymax = observation
                    other = fit + self.width_fit if side == 0 else fit - self.width_fit
                    fits = [fit, other] if side == 0 else [other, fit]
                    centers = []
                    for y in range(ymax, ymin - 1, -15):
                        left, right = (float(np.polyval(f, y)) for f in fits)
                        if .2 * w < right - left < .8 * w and 0 <= (left + right) / 2 < w:
                            centers.append(((left + right) / 2, y))
                    if len(centers) < 6:
                        continue
                    result = self._accept(centers, fits, stamp, value, mask, 'single')
                    if result is not None:
                        return result
                    rejected = True
        # Reacquisition uses strong CURRENT tape, not an extension of blind prediction.
        # A recent learned normal width is retained separately from the narrow tracker.
        if (not rejected and self.paired_stamp is not None and self.fits is not None
                and self.normal_width is not None
                and stamp - self.paired_stamp <= self.reacquisition_age):
            choices = []
            for value, mask in reversed(masks):
                for fit, ymin, ymax in boundary_candidates(mask, hsv):
                    ys = np.linspace(ymin, ymax, 9)
                    distances = [float(np.median(abs(np.polyval(fit, ys) - np.polyval(f, ys))))
                                 for f in self.fits]
                    side = int(np.argmin(distances))
                    if min(distances) > .25 * w or abs(distances[0] - distances[1]) < .15 * w:
                        continue
                    centers = normal_centers(fit, ymin, ymax, side, self.normal_width, (h, w))
                    if centers:
                        choices.append((distances[side], side, fit, centers, value, mask))
                if choices:
                    break
            choices.sort(key=lambda c: c[0])
            if choices and (len(choices) == 1 or choices[1][0] - choices[0][0] >= 20):
                _, side, fit, centers, value, mask = choices[0]
                target = min(centers, key=lambda p: abs(p[1] - 350.))[0]
                previous = self.pending
                confirmed = (previous is not None and previous[2] == side
                             and 0 < stamp - previous[0] <= .2
                             and abs(target - previous[1]) <= .06 * w)
                self.pending = (stamp, target, side)
                if confirmed:
                    other = fit + self.width_fit if side == 0 else fit - self.width_fit
                    fits = [fit, other] if side == 0 else [other, fit]
                    result = self._accept(centers, fits, stamp, value, mask, 'reacquired')
                    if result is not None:
                        return result
                    rejected = True
            else:
                self.pending = None
        else:
            self.pending = None
        # Predict from two recent observed targets, never from a previous prediction.
        age = stamp - self.observed_stamp if self.observed_stamp is not None else math.inf
        if not rejected and self.centers and age <= self.prediction_age:
            shift = float(np.clip(self.velocity * age, -.05 * w, .05 * w))
            predicted = [(x + shift, y) for x, y in self.centers]
            if all(0 <= x < w for x, _ in predicted):
                return RecoveryResult(predicted, 'ESTIMATED', None, empty, 'predicted', .3)
        return RecoveryResult([], 'jump_rejected' if rejected else 'NO_LANE', None, empty)
