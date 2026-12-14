"""Immutable sensor snapshots; this module needs neither ROS nor Qt."""

from collections import deque
from dataclasses import dataclass, replace
import math
from threading import Lock
import time


FINGER_NAMES = ('小指', '无名指', '中指', '食指', '拇指')
SIDES = ('left', 'right')


def _force(value):
    value = float(value)
    # The driver scales the device's 0xffff sentinel along with force values.
    if not math.isfinite(value) or math.isclose(value, 655.35, abs_tol=1e-6):
        return math.nan
    return value


@dataclass(frozen=True)
class TouchSample:
    stamp: float
    received_at: float
    valid: bool
    normal: tuple
    tangential: tuple
    direction: tuple
    direction_valid: tuple
    proximity: tuple
    palm: tuple

    @classmethod
    def from_message(cls, message, received_at=None):
        """Decode register-order values without guessing physical palm positions."""
        fields = (message.normal_force_n, message.tangential_force_n,
                  message.direction_deg, message.direction_valid, message.proximity)
        if any(len(values) != 5 for values in fields) or len(message.palm_raw) != 9:
            raise ValueError('TouchState must contain five fingers and nine palm words')
        normal = tuple(_force(value) for value in message.normal_force_n)
        tangential = tuple(_force(value) for value in message.tangential_force_n)
        directions = tuple(int(value) for value in message.direction_deg)
        direction_valid = tuple(
            bool(flag) and 0 <= angle <= 359 and math.isfinite(force)
            for flag, angle, force in zip(message.direction_valid, directions, tangential))
        palms = []
        for offset in (0, 3, 6):
            raw = message.palm_raw[offset:offset + 3]
            normal_palm, tangent_palm = (_force(value * 0.01) for value in raw[:2])
            angle = float(raw[2])
            if not 0 <= angle <= 359 or not math.isfinite(tangent_palm):
                angle = math.nan
            palms.append((normal_palm, tangent_palm, angle))
        stamp = float(message.header.stamp.sec) + message.header.stamp.nanosec * 1e-9
        return cls(
            stamp=stamp,
            received_at=time.monotonic() if received_at is None else float(received_at),
            valid=bool(message.valid), normal=normal, tangential=tangential,
            direction=directions, direction_valid=direction_valid,
            proximity=tuple(int(value) for value in message.proximity), palm=tuple(palms))


@dataclass(frozen=True)
class HandStatus:
    connected: bool
    enabled: bool
    stale: bool
    status: str
    received_at: float

    @classmethod
    def from_message(cls, message, received_at=None):
        return cls(bool(message.connected), bool(message.enabled), bool(message.stale),
                   str(message.status),
                   time.monotonic() if received_at is None else float(received_at))


def freshness(sample, now=None, timeout=3.0):
    """Use a monotonic receive clock so stalled ROS time cannot hide a lost stream."""
    if sample is None:
        return 'waiting'
    if not sample.valid:
        return 'invalid'
    current = time.monotonic() if now is None else float(now)
    if current - sample.received_at > timeout:
        return 'stale'
    return 'live'


class SensorStore:
    """Small synchronized handoff from the ROS worker to the GUI thread.

    Duplicate acquisition stamps cannot extend a sample's lifetime or resurrect
    an invalidated sample. Invalidation clears the curve history while retaining
    the cached sample for a greyed-out display. A backwards stamp starts a new
    history segment, which also permits replay after a clock reset.
    """

    def __init__(self, max_samples=6000):
        if not isinstance(max_samples, int) or max_samples < 2:
            raise ValueError('max_samples must be an integer of at least two')
        self._lock = Lock()
        self._samples = dict.fromkeys(SIDES)
        self._status = dict.fromkeys(SIDES)
        self._history = {side: deque(maxlen=max_samples) for side in SIDES}

    def push_touch(self, side, sample):
        with self._lock:
            previous = self._samples[side]
            if not sample.valid:
                # Never join valid curve points across a known invalid interval,
                # even when the interruption is shorter than the stale timeout.
                self._history[side].clear()
            if previous is not None and sample.stamp == previous.stamp:
                # Invalidation is meaningful even though the driver's stamp stays
                # at the time of its last successful acquisition.
                self._samples[side] = replace(
                    previous, valid=previous.valid and sample.valid)
                return
            if previous is not None and sample.stamp < previous.stamp:
                self._history[side].clear()
            self._samples[side] = sample
            if sample.valid:
                self._history[side].append(sample)

    def push_status(self, side, status):
        with self._lock:
            self._status[side] = status

    def snapshot(self, side):
        with self._lock:
            return (self._samples[side], self._status[side], tuple(self._history[side]))
