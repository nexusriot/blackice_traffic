"""Programs sending far more than usual, and large uploads to new places."""
import math
import time
from typing import Dict, List, Optional, Tuple

from blackice.util.fmt import human_bytes


HOUR = 3600.0


def hour_of(ts: float) -> float:
    return math.floor(float(ts) / HOUR) * HOUR


def percentile(values: List[float], q: float) -> float:
    if not values:
        return 0.0
    ordered = sorted(values)
    idx = min(len(ordered) - 1, max(0, int(math.ceil(q * len(ordered))) - 1))
    return float(ordered[idx])


class UploadMonitor:
    """A program sending far more than it usually does in an hour.

    Fed with per-process TCP byte deltas (from `ss`), bucketed by clock hour.
    A program's "usual" is the 95th percentile of its recorded hourly uploads;
    it is reported when the current hour passes FACTOR times that and an
    absolute FLOOR, so a program that normally sends 2 KB does not raise an
    alarm over 20 KB. Programs with fewer than MIN_HOURS of history are not
    judged — there is no "usual" yet."""

    FACTOR = 5.0
    FLOOR = 20_000_000          # bytes in one hour
    MIN_HOURS = 12

    def __init__(self, profiles: Optional[Dict[str, List[float]]] = None):
        #: {process: [hourly tx bytes from earlier hours]}
        self.profiles: Dict[str, List[float]] = profiles or {}
        self._usual: Dict[str, float] = {}
        self._hour = 0.0
        self._current: Dict[str, float] = {}
        self._reported: set = set()

    def usual(self, process: str) -> Optional[float]:
        if process in self._usual:
            return self._usual[process]
        history = [v for v in self.profiles.get(process, []) if v > 0]
        value = percentile(history, 0.95) if len(history) >= self.MIN_HOURS else None
        self._usual[process] = value
        return value

    def feed(self, deltas: Dict[str, Tuple[int, int]], now: Optional[float] = None) -> List[dict]:
        """Add {process: (rx, tx)} deltas; return new findings, each once per
        process per hour: {process, sent, usual, hour, label}."""
        now = time.time() if now is None else float(now)
        hour = hour_of(now)
        if hour != self._hour:
            self._hour, self._current, self._reported = hour, {}, set()
        findings = []
        for process, (_rx, tx) in (deltas or {}).items():
            if not tx:
                continue
            sent = self._current[process] = self._current.get(process, 0.0) + float(tx)
            if process in self._reported:
                continue
            usual = self.usual(process)
            if usual is None or sent < self.FLOOR or sent < self.FACTOR * usual:
                continue
            self._reported.add(process)
            findings.append({"process": process, "sent": sent, "usual": usual, "hour": hour,
                             "label": upload_label(process, sent, usual)})
        return findings


def upload_label(process: str, sent: float, usual: float) -> str:
    return (f"UPLOAD {human_bytes(sent)}/h FROM {process} "
            f"(usual ≤ {human_bytes(usual)}/h)")


#: one endpoint receiving at least this much counts as a large upload
NEW_DESTINATION_FLOOR = 10_000_000


UPLOAD_TO_NEW = "UPLOAD TO NEW DESTINATION"


def upload_to_new_destination(point: dict) -> List[str]:
    """A large upload to somewhere this machine — or this program — has never
    talked to before. Needs the history baselines (NEW / NEW FOR) to mean
    anything, which is why it reads their verdicts instead of its own."""
    sent = int(point.get("tx_bytes", 0) or 0)
    if sent < NEW_DESTINATION_FLOOR:
        return []
    novel = bool(point.get("new")) or any(
        "NEW FOR" in str(lbl) for lbl in point.get("anomaly") or [])
    if not novel:
        return []
    return [f"{UPLOAD_TO_NEW} {human_bytes(sent)}"]
