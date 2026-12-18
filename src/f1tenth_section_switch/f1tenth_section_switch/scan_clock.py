"""Validate ROS stamps or align a device-relative LaserScan clock with ROS time."""

from dataclasses import dataclass

from .core import stamp_is_fresh


SCAN_CLOCK_MODES = ('ros', 'sensor_relative')
_EPOCH_2000_NS = 946_684_800_000_000_000


@dataclass(frozen=True)
class ScanStamp:
    reason: str
    stamp_ns: int | None = None


class ScanClock:
    def __init__(self, mode, timeout_s, confirm_s):
        if mode not in SCAN_CLOCK_MODES:
            raise ValueError(f'scan_clock must be one of {SCAN_CLOCK_MODES}')
        self.mode = mode
        self.timeout_s = timeout_s
        self.timeout_ns = round(timeout_s * 1e9)
        self.confirm_ns = round(confirm_s * 1e9)
        self.last_arrival = None
        self.last_ros = None
        self.last_source = None
        self.last_output = None
        self.epoch = None
        self.offset_ns = None
        self.confirm_from = None
        self.may_restart = False

    def accept(self, source_ns, received_ros_ns, received_steady_ns):
        """Use actual arrivals; a duplicate can neither re-anchor nor refresh a scan."""
        if self.last_ros is not None and received_ros_ns < self.last_ros:
            return ScanStamp('ROS_CLOCK_REVERSED')
        if self.last_arrival is not None and received_steady_ns <= self.last_arrival:
            return ScanStamp('NON_ADVANCING_RECEIPT')
        if self.last_arrival is not None and received_steady_ns - self.last_arrival > self.timeout_ns:
            self.confirm_from = None
            self.may_restart = True
        self.last_arrival, self.last_ros = received_steady_ns, received_ros_ns
        if source_ns <= 0 or received_ros_ns <= 0:
            return ScanStamp('INVALID_STAMP')
        if source_ns == self.last_source:
            return ScanStamp('DUPLICATE_SCAN')

        if self.mode == 'ros':
            stamp = source_ns
            if self.last_source is not None and source_ns < self.last_source:
                return ScanStamp('SENSOR_CLOCK_REVERSED')
        else:
            # A stale wall-clock timestamp must not enter the device-clock path.
            if source_ns >= _EPOCH_2000_NS:
                return ScanStamp('EXPECTED_SENSOR_RELATIVE_STAMP')
            reset = self.last_source is not None and source_ns < self.last_source
            if reset and not self.may_restart:
                return ScanStamp('SENSOR_CLOCK_REVERSED')
            if self.epoch is None or reset:
                self.epoch = (source_ns, received_steady_ns)
                self.offset_ns = received_ros_ns - source_ns
                self.confirm_from = None
            epoch_source, epoch_steady = self.epoch
            if (source_ns - epoch_source) - (received_steady_ns - epoch_steady) > self.timeout_ns:
                return ScanStamp('SENSOR_CLOCK_OUT_OF_WINDOW')
            # Only move the estimate earlier within an epoch. Late packets cannot
            # make a measurement newer or replace the epoch after a receive gap.
            self.offset_ns = min(self.offset_ns, received_ros_ns - source_ns)
            stamp = source_ns + self.offset_ns
            if not stamp_is_fresh(stamp, received_ros_ns, self.timeout_s):
                return ScanStamp('SENSOR_CLOCK_OUT_OF_WINDOW')
            self.last_source = source_ns
            if self.confirm_from is None:
                self.confirm_from = (source_ns, received_steady_ns)
            first_source, first_steady = self.confirm_from
            if min(source_ns - first_source, received_steady_ns - first_steady) < self.confirm_ns:
                return ScanStamp('WAIT_SENSOR_CLOCK')

        if not stamp_is_fresh(stamp, received_ros_ns, self.timeout_s):
            return ScanStamp('STALE_ROS_STAMP')
        if self.last_output is not None and stamp <= self.last_output:
            return ScanStamp('NON_ADVANCING_STAMP')
        self.last_source, self.last_output = source_ns, stamp
        self.may_restart = False
        return ScanStamp('ACCEPTED', stamp)
