"""Low-rate latency logs for camera callbacks without another image subscriber."""

import time
from collections import deque
from statistics import median


class FrameTiming:
    def __init__(self, clock, logger, stage):
        self.clock = clock
        self.logger = logger
        self.stage = stage
        self.last_input = None
        self.window_start = None
        self.last_stamp_ns = 0
        self.ages = deque(maxlen=120)
        self.gaps = deque(maxlen=120)
        self.work = deque(maxlen=120)
        self.errors = 0
        self.parts = {}
        self.last_mark = None

    def start(self, stamp):
        started = time.monotonic_ns()
        self.last_mark = started
        if self.window_start is None:
            self.window_start = started
        if self.last_input is not None:
            self.gaps.append((started - self.last_input) / 1e6)
        self.last_input = started
        self.last_stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if self.last_stamp_ns > 0:
            self.ages.append((self.clock.now().nanoseconds - self.last_stamp_ns) / 1e6)
        return started

    def record(self, name, milliseconds):
        self.parts.setdefault(name, deque(maxlen=120)).append(milliseconds)

    def mark(self, name):
        """Record elapsed wall time since start or the previous mark."""
        now = time.monotonic_ns()
        self.parts.setdefault(name, deque(maxlen=120)).append(
            (now - self.last_mark) / 1e6
        )
        self.last_mark = now

    @staticmethod
    def summary(samples):
        return f'{median(samples):.1f}/{max(samples):.1f}' if samples else 'n/a'

    def finish(self, started, failed):
        now = time.monotonic_ns()
        self.work.append((now - started) / 1e6)
        self.errors += int(failed)
        if now - self.window_start < 2_000_000_000:
            return
        self.logger.info(
            f'camera_timing stage={self.stage} samples={len(self.work)} errors={self.errors} '
            f'last_stamp_ns={self.last_stamp_ns} (median/max ms) '
            f'input_age={self.summary(self.ages)} input_gap={self.summary(self.gaps)} '
            f'callback={self.summary(self.work)} '
            + ' '.join(f'{name}={self.summary(values)}' for name, values in self.parts.items())
        )
        self.window_start = now
        self.ages.clear()
        self.gaps.clear()
        self.work.clear()
        self.parts.clear()
        self.errors = 0
