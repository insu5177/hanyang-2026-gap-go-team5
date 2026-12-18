from f1tenth_section_switch.scan_clock import ScanClock


EPOCH = 1_796_119_960_940_288_256
DEVICE = 695_978_000_000
STEP = 50_000_000
STEADY = 10_000_000_000


def test_ros_time_is_preserved_and_old_or_future_scans_cannot_refresh_it():
    clock = ScanClock('ros', .30, .30)
    assert clock.accept(EPOCH, EPOCH + 10_000_000, STEADY).stamp_ns == EPOCH
    assert clock.accept(EPOCH, EPOCH + 50_000_000, STEADY + STEP).reason == 'DUPLICATE_SCAN'
    assert clock.accept(EPOCH + 1, EPOCH + 400_000_000, STEADY + 2*STEP).reason == 'STALE_ROS_STAMP'
    assert clock.accept(EPOCH + 900_000_000, EPOCH + 450_000_000, STEADY + 3*STEP).stamp_ns is None
    assert clock.last_output == EPOCH


def warm_up(clock, device=DEVICE, epoch=EPOCH, steady=STEADY):
    for i in range(6):
        result = clock.accept(device + STEP*i, epoch + STEP*i, steady + STEP*i)
        assert result.reason == 'WAIT_SENSOR_CLOCK'
    return clock.accept(device + 6*STEP, epoch + 6*STEP, steady + 6*STEP)


def test_sensor_clock_requires_distinct_arrivals_and_waits_again_after_silence():
    clock = ScanClock('sensor_relative', .30, .30)
    assert warm_up(clock).stamp_ns == EPOCH + 6*STEP
    outage = 5_454_000_000
    after = 6*STEP + outage
    assert clock.accept(DEVICE + 6*STEP, EPOCH + after, STEADY + after).reason == 'DUPLICATE_SCAN'
    restart = 12_000_000
    first = after + STEP
    assert warm_up(clock, restart, EPOCH + first, STEADY + first).stamp_ns == EPOCH + first + 6*STEP


def test_device_clock_rejects_ros_stamps_and_unsignaled_resets():
    clock = ScanClock('sensor_relative', .30, .30)
    assert clock.accept(EPOCH, EPOCH, STEADY).reason == 'EXPECTED_SENSOR_RELATIVE_STAMP'
    assert warm_up(clock, DEVICE, EPOCH + STEP, STEADY + STEP).stamp_ns == EPOCH + 7*STEP
    assert clock.accept(STEP, EPOCH + 8*STEP, STEADY + 8*STEP).reason == 'SENSOR_CLOCK_REVERSED'
    assert clock.accept(DEVICE + 9*STEP, EPOCH - STEP, STEADY + 9*STEP).reason == 'ROS_CLOCK_REVERSED'


def test_continuous_late_scans_never_reanchor_to_now():
    clock = ScanClock('sensor_relative', .30, .30)
    warm_up(clock)
    for i in range(1, 15):
        outcome = clock.accept(DEVICE + 6*STEP + i*1_000_000, EPOCH + (6+i)*STEP, STEADY + (6+i)*STEP)
        if i >= 7:
            assert outcome.reason == 'SENSOR_CLOCK_OUT_OF_WINDOW'
    assert clock.last_output < EPOCH + 7*STEP


def test_warmup_does_not_confirm_a_burst_of_queued_sensor_frames():
    clock = ScanClock('sensor_relative', .30, .30)
    for i in range(10):
        result = clock.accept(DEVICE + i*STEP, EPOCH + i*1_000_000, STEADY + i*1_000_000)
        assert result.stamp_ns is None
    assert clock.last_output is None


def test_late_continuing_packets_after_gap_keep_the_prior_clock_alignment():
    clock = ScanClock('sensor_relative', .30, .30)
    warm_up(clock)
    delayed = 6*STEP + 338_000_000
    for i in range(6):
        # The first scan after the gap is from the old stream. Queued scans
        # advance the sensor stamp normally but arrive nearly together.
        receipt = delayed + i*1_000_000
        result = clock.accept(DEVICE + (7+i)*STEP, EPOCH + receipt, STEADY + receipt)
        assert result.reason == 'WAIT_SENSOR_CLOCK'
    for i in range(1, 7):
        receipt = delayed + 5_000_000 + i*STEP
        source = DEVICE + (12+i)*STEP
        result = clock.accept(source, EPOCH + receipt, STEADY + receipt)
    assert result.stamp_ns == EPOCH + 18*STEP
    assert result.stamp_ns < EPOCH + receipt


def test_reset_after_queued_old_scan_and_initial_fast_sensor_progress():
    clock = ScanClock('sensor_relative', .30, .30)
    warm_up(clock)
    delayed = 6*STEP + 3_148_000_000
    assert clock.accept(DEVICE + 7*STEP, EPOCH + delayed, STEADY + delayed).stamp_ns is None
    restart = delayed + 4_000_000
    for i, advance in enumerate((0, 200, 250, 399, 449, 499, 549)):
        receipt = restart + i*STEP
        result = clock.accept(636_000_000 + advance*1_000_000, EPOCH + receipt, STEADY + receipt)
        if i < 6:
            assert result.reason == 'WAIT_SENSOR_CLOCK'
    assert result.stamp_ns == EPOCH + receipt
