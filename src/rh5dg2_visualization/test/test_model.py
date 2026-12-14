"""Sensor validity and sample-lifetime regressions without ROS or hardware."""

from dataclasses import replace
import math
from types import SimpleNamespace

from rh5dg2_visualization.model import HandStatus, SensorStore, TouchSample, freshness


def message():
    return SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=123, nanosec=500000000)),
        valid=True, normal_force_n=[0.1, 0.2, 0.3, 0.4, 0.5],
        tangential_force_n=[0.2] * 5, direction_deg=[0, 90, 180, 270, 359],
        direction_valid=[True] * 5, proximity=[0x123456, 1, 2, 3, 0xFFFFFF],
        palm_raw=[100, 50, 90, 200, 100, 180, 300, 150, 270])


def test_message_preserves_finger_order_24_bit_proximity_and_palm_triples():
    sample = TouchSample.from_message(message(), received_at=10)
    assert sample.stamp == 123.5
    assert sample.normal == (0.1, 0.2, 0.3, 0.4, 0.5)
    assert sample.proximity == (0x123456, 1, 2, 3, 0xFFFFFF)
    assert sample.palm == ((1.0, 0.5, 90), (2.0, 1.0, 180), (3.0, 1.5, 270))


def test_force_sentinels_and_invalid_directions_never_become_arrows():
    source = message()
    source.normal_force_n[1] = 655.35
    source.tangential_force_n[2] = 655.35
    source.direction_deg[3] = 65535
    source.direction_valid[4] = False
    source.palm_raw = [65535, 2, 65535, 2, 65535, 90, 2, 4, 360]
    sample = TouchSample.from_message(source, received_at=10)
    assert math.isnan(sample.normal[1])
    assert math.isnan(sample.tangential[2])
    assert sample.direction_valid == (True, True, False, False, False)
    assert math.isnan(sample.palm[0][0])
    assert all(math.isnan(palm[2]) for palm in sample.palm)


def test_freshness_uses_monotonic_receipt_age_and_invalidation():
    sample = TouchSample.from_message(message(), received_at=10)
    assert freshness(None, 10, 3) == 'waiting'
    assert freshness(sample, 12, 3) == 'live'
    assert freshness(sample, 14, 3) == 'stale'
    assert freshness(replace(sample, valid=False), 10, 3) == 'invalid'


def test_duplicate_frames_cannot_extend_lifetime_or_resurrect_invalid_data():
    store = SensorStore()
    sample = TouchSample.from_message(message(), received_at=10)
    store.push_touch('left', sample)
    store.push_touch('left', replace(sample, received_at=12))
    latest, _, history = store.snapshot('left')
    assert latest.received_at == 10
    assert len(history) == 1
    assert freshness(latest, 14, 3) == 'stale'
    store.push_touch('left', replace(sample, valid=False, received_at=15))
    store.push_touch('left', replace(sample, received_at=16))
    latest, _, history = store.snapshot('left')
    assert not latest.valid
    assert latest.received_at == 10
    assert not history
    store.push_touch('left', replace(sample, stamp=124.5, received_at=17))
    assert store.snapshot('left')[0].valid


def test_history_is_bounded_side_isolated_and_excludes_invalid_frames():
    store = SensorStore(max_samples=3)
    sample = TouchSample.from_message(message(), received_at=10)
    for index in range(5):
        store.push_touch('left', replace(sample, stamp=sample.stamp + index))
    assert [point.stamp for point in store.snapshot('left')[2]] == [125.5, 126.5, 127.5]
    store.push_touch('left', replace(sample, stamp=130, valid=False))
    latest, _, history = store.snapshot('left')
    assert not latest.valid
    assert not history
    assert store.snapshot('right') == (None, None, ())


def test_short_invalid_interval_clears_curve_but_keeps_cached_sample():
    store = SensorStore()
    sample = TouchSample.from_message(message(), received_at=10)
    store.push_touch('left', sample)
    store.push_touch('right', sample)
    store.push_touch('left', replace(sample, valid=False, received_at=10.1))
    latest, _, history = store.snapshot('left')
    assert latest.normal == sample.normal
    assert not latest.valid and not history
    assert len(store.snapshot('right')[2]) == 1
    recovered = replace(sample, stamp=sample.stamp + 0.2, received_at=10.2)
    store.push_touch('left', recovered)
    assert store.snapshot('left')[2] == (recovered,)


def test_clock_reset_starts_new_history_segment():
    store = SensorStore()
    sample = TouchSample.from_message(message(), received_at=10)
    store.push_touch('left', sample)
    store.push_touch('left', replace(sample, stamp=1.0, received_at=20))
    assert [point.stamp for point in store.snapshot('left')[2]] == [1.0]


def test_status_uses_independent_receive_time():
    source = SimpleNamespace(connected=False, enabled=False, stale=True, status='offline')
    status = HandStatus.from_message(source, received_at=18)
    store = SensorStore()
    store.push_status('right', status)
    assert store.snapshot('right') == (None, status, ())
    assert status.received_at == 18
