"""Socket-state piles that are climbing: CLOSE_WAIT leaks, SYN_SENT failures."""
import collections
import time
from typing import Dict, List, Optional


class SocketHealthMonitor:
    """Make the socket-state histogram say something.

    state_color() already explains why these two states matter — a pile of
    CLOSE_WAIT is a process leaking sockets, a pile of SYN_SENT is something
    failing to connect — and then the app drew the bar and said nothing. A
    level alone is not news (a busy server legitimately holds thousands of
    TIME_WAIT), so a report needs both a threshold and a climb."""

    WINDOW = 10
    MIN_SAMPLES = 4
    REPEAT_SECONDS = 300.0
    THRESHOLDS = {"CLOSE_WAIT": 32, "SYN_SENT": 16}
    EXPLANATIONS = {
        "CLOSE_WAIT": "a process is not closing its sockets",
        "SYN_SENT": "connections are not completing — unreachable host, "
                    "blocked port or packet loss",
    }

    def __init__(self):
        self._series: Dict[str, collections.deque] = {}
        self._reported: Dict[str, float] = {}

    def feed(self, counts: Dict[str, int], now: Optional[float] = None) -> List[str]:
        """Record one histogram; return the lines worth logging."""
        now = time.time() if now is None else now
        messages: List[str] = []
        for state, threshold in self.THRESHOLDS.items():
            n = int((counts or {}).get(state, 0) or 0)
            series = self._series.setdefault(state, collections.deque(maxlen=self.WINDOW))
            series.append(n)
            if len(series) < self.MIN_SAMPLES or n < threshold:
                continue
            if n <= series[0]:
                continue  # at or below where this window started: not climbing
            last = self._reported.get(state)
            if last is not None and now - last < self.REPEAT_SECONDS:
                continue
            self._reported[state] = now
            messages.append(
                f"{n} sockets in {state} and climbing (from {series[0]}) — "
                f"{self.EXPLANATIONS[state]}")
        return messages
