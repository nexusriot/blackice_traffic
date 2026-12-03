"""Endpoints contacted on a metronome."""
import collections
import math
from typing import List, Optional, Tuple


class BeaconDetector:
    """Spot endpoints that are contacted on a metronome.

    Malware that phones home does it on a timer, and regularity is the thing
    about it that is hard to hide. This measures the interval between sightings
    of an endpoint and reports its period and jitter — a measurement, not a
    verdict, because a software updater polling every ten minutes looks exactly
    the same and only the user knows which is which.

    Only newly observed sockets feed the detector; persistent sockets and
    the initial snapshot are excluded. Connections shorter than the polling
    interval and reconnects reusing the same tuple between scans are invisible.
    MIN_PERIOD keeps very short application bursts out of the report."""

    MIN_EVENTS = 7
    MAX_EVENTS = 64
    MIN_PERIOD = 45.0
    MAX_JITTER_RATIO = 0.15
    MAX_TRACKED = 4000

    def __init__(self):
        self._events: "collections.OrderedDict[str, collections.deque]" = \
            collections.OrderedDict()

    def observe(self, key: str, ts: float):
        series = self._events.get(key)
        if series is None:
            if len(self._events) >= self.MAX_TRACKED:
                self._events.popitem(last=False)
            series = self._events[key] = collections.deque(maxlen=self.MAX_EVENTS)
        elif series and ts - series[-1] <= 0:
            return
        series.append(float(ts))
        self._events.move_to_end(key)

    def verdict(self, key: str) -> Optional[dict]:
        """{period, jitter, samples} when this endpoint keeps a rhythm."""
        series = self._events.get(key)
        if series is None or len(series) < self.MIN_EVENTS:
            return None
        gaps = [b - a for a, b in zip(series, list(series)[1:])]
        if not gaps:
            return None
        mean = sum(gaps) / len(gaps)
        if mean < self.MIN_PERIOD:
            return None
        variance = sum((g - mean) ** 2 for g in gaps) / len(gaps)
        jitter = math.sqrt(variance)
        if jitter > mean * self.MAX_JITTER_RATIO:
            return None
        return {"period": mean, "jitter": jitter, "samples": len(series)}

    @staticmethod
    def describe(verdict: dict) -> str:
        return (f"BEACON ~{verdict['period']:.0f}s ±{verdict['jitter']:.0f}s"
                f" ×{verdict['samples']}")

    def beacons(self) -> List[Tuple[str, dict]]:
        found = ((key, self.verdict(key)) for key in self._events)
        return [(k, v) for k, v in found if v]
