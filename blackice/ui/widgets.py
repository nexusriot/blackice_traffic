"""Reusable painted widgets and overlays."""
import collections
import math
import random
import time
from typing import Dict, List, Optional, Tuple

from PyQt6 import QtCore, QtGui, QtWidgets
from PyQt6.QtCore import Qt

from blackice.core.sensors.proctraffic import ProcTrafficSampler
from blackice.util.fmt import clamp, human_bps
from blackice.ui.theme import AMBER, BG, FX_LEVELS, GRID, HackerFont, PHOSPHOR, PHOSPHOR_DIM, RED, _FX_GAIN, state_color


class AnimatedOverlay(QtWidgets.QWidget):
    """Transparent overlay whose repaint timer only ticks while visible."""
    interval_ms = 33

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents, True)
        self.setAttribute(Qt.WidgetAttribute.WA_NoSystemBackground, True)
        self.setAttribute(Qt.WidgetAttribute.WA_TranslucentBackground, True)
        self.gain = 1.0
        self.level = "FULL"
        self._timer = QtCore.QTimer(self)
        self._timer.timeout.connect(self._tick)

    def set_intensity(self, level: str):
        """OFF hides the overlay outright, which also stops its timer through
        hideEvent — an invisible effect should not be burning a repaint every
        33 ms."""
        self.level = level if level in FX_LEVELS else "FULL"
        self.gain = _FX_GAIN[self.level]
        self.setVisible(self.gain > 0.0)
        self.update()

    def _tick(self):
        raise NotImplementedError

    def set_running(self, run: bool):
        if self.gain <= 0.0:
            run = False
        if run:
            if self.isVisible() and not self._timer.isActive():
                self._timer.start(self.interval_ms)
        else:
            self._timer.stop()

    def showEvent(self, e):
        super().showEvent(e)
        self.set_running(True)

    def hideEvent(self, e):
        super().hideEvent(e)
        self.set_running(False)


class ScanlinesOverlay(AnimatedOverlay):
    """Transparent scanlines + subtle flicker overlay."""
    interval_ms = 33

    def __init__(self, parent=None):
        super().__init__(parent)
        self._phase = 0.0

    def _tick(self):
        self._phase += 0.10
        self.update()

    def paintEvent(self, e):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing, False)

        w, h = self.width(), self.height()
        p.setOpacity(0.18 * self.gain)
        pen = QtGui.QPen(QtGui.QColor(0, 0, 0, 255))
        for y in range(0, h, 3):
            alpha = 35 + int(20 * (0.5 + 0.5 * math.sin((y * 0.08) + self._phase)))
            c = QtGui.QColor(0, 0, 0, alpha)
            pen.setColor(c)
            p.setPen(pen)
            p.drawLine(0, y, w, y)

        p.setOpacity(0.25 * self.gain)
        grad = QtGui.QRadialGradient(w * 0.5, h * 0.5, max(w, h) * 0.75)
        grad.setColorAt(0.0, QtGui.QColor(0, 0, 0, 0))
        grad.setColorAt(1.0, QtGui.QColor(0, 0, 0, 220))
        p.fillRect(self.rect(), grad)

        p.setOpacity((0.04 + random.random() * 0.03) * self.gain)
        p.fillRect(self.rect(), QtGui.QColor(255, 255, 255, 255))


class MatrixRain(AnimatedOverlay):
    """Simple matrix-rain background."""
    interval_ms = 50

    def __init__(self, parent=None):
        super().__init__(parent)
        self.cols = []
        self.char_set = list("01abcdef#$%&*+<>/\\|[]{}()~")

    def resizeEvent(self, e):
        super().resizeEvent(e)
        self._init_cols()

    def _init_cols(self):
        w = max(1, self.width())
        col_w = 12
        n = max(8, w // col_w)
        self.cols = []
        for i in range(n):
            self.cols.append({
                "x": i * col_w + random.randint(0, 3),
                "y": random.randint(-self.height(), 0),
                "speed": random.randint(10, 28),
                "len": random.randint(10, 26),
            })

    def _tick(self):
        if not self.cols:
            self._init_cols()
        for c in self.cols:
            c["y"] += c["speed"]
            if c["y"] - (c["len"] * 14) > self.height():
                c["y"] = random.randint(-self.height(), 0)
                c["speed"] = random.randint(10, 28)
                c["len"] = random.randint(10, 26)
        self.update()

    def paintEvent(self, e):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing, False)
        p.setFont(HackerFont.mono(10))

        p.setOpacity(0.20 * self.gain)
        for c in self.cols:
            x = c["x"]
            y = c["y"]
            for i in range(c["len"]):
                ch = random.choice(self.char_set)
                yy = y - i * 14
                if 0 <= yy <= self.height():
                    if i == 0:
                        p.setPen(QtGui.QPen(PHOSPHOR))
                        p.setOpacity(0.30 * self.gain)
                    else:
                        p.setPen(QtGui.QPen(PHOSPHOR_DIM))
                        p.setOpacity(0.16 * self.gain)
                    p.drawText(x, yy, ch)


class Oscilloscope(QtWidgets.QWidget):
    """Hacker-style bandwidth waveform (RX/TX)."""
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumHeight(90)
        self._rx = [0.0] * 240
        self._tx = [0.0] * 240
        self._max = 1.0

    def reset(self):
        """Drop the waveform history (e.g. after an interface switch, where
        the retained samples belong to a different NIC)."""
        self._rx = [0.0] * len(self._rx)
        self._tx = [0.0] * len(self._tx)
        self._max = 1.0
        self.update()

    def push(self, rx_bps: float, tx_bps: float):
        self._rx.pop(0); self._rx.append(rx_bps)
        self._tx.pop(0); self._tx.append(tx_bps)
        self._max = max(1.0, max(max(self._rx), max(self._tx)) * 1.10)
        self.update()

    def paintEvent(self, e):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing, True)
        p.fillRect(self.rect(), BG)

        w, h = self.width(), self.height()

        p.setPen(QtGui.QPen(GRID, 1))
        for x in range(0, w, 40):
            p.drawLine(x, 0, x, h)
        for y in range(0, h, 20):
            p.drawLine(0, y, w, y)

        p.setFont(HackerFont.mono(9))
        p.setPen(QtGui.QPen(PHOSPHOR_DIM))
        p.drawText(10, 16, "BANDWIDTH WAVEFORM (RX/TX)")

        def poly(values):
            pts = []
            n = len(values)
            for i, v in enumerate(values):
                x = (i / (n - 1)) * (w - 1)
                y = h - 1 - (v / self._max) * (h - 26)
                pts.append(QtCore.QPointF(x, y))
            return QtGui.QPolygonF(pts)

        p.setPen(QtGui.QPen(PHOSPHOR, 2))
        p.setOpacity(0.85)
        p.drawPolyline(poly(self._rx))

        p.setPen(QtGui.QPen(AMBER, 2))
        p.setOpacity(0.75)
        p.drawPolyline(poly(self._tx))

        p.setOpacity(1.0)
        p.setPen(QtGui.QPen(PHOSPHOR_DIM))
        p.drawText(w - 190, 16, f"scale max: {human_bps(self._max)}")


class HistoryGraph(QtWidgets.QWidget):
    """Rolling time-series graph for bandwidth history."""

    WINDOWS = {"5 MIN": 300, "15 MIN": 900, "30 MIN": 1800}

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumHeight(120)
        self._window = 300
        self._data: Dict[str, collections.deque] = {}
        self._selected_iface = "ALL"

    def set_window(self, seconds: int):
        self._window = seconds
        self.update()

    def set_iface(self, iface: str):
        self._selected_iface = iface
        self.update()

    def push(self, ts: float, snap: dict):
        for iface, v in snap.items():
            if not isinstance(v, dict) or "rx_bps" not in v:
                continue
            if iface not in self._data:
                self._data[iface] = collections.deque(maxlen=1800)
            self._data[iface].append((ts, v["rx_bps"], v["tx_bps"]))

        # Drop NICs that stopped reporting (transient docker/veth names) so
        # _data does not keep a deque per name ever seen.
        stale_before = ts - max(self.WINDOWS.values())
        for gone in [k for k, d in self._data.items() if not d or d[-1][0] < stale_before]:
            del self._data[gone]

        self.update()

    def _get_series(self) -> List[Tuple[float, float, float]]:
        src_key = "_totals" if self._selected_iface == "ALL" else self._selected_iface
        src = self._data.get(src_key, collections.deque())
        cutoff = time.time() - self._window
        return [(ts, rx, tx) for ts, rx, tx in src if ts >= cutoff]

    def paintEvent(self, e):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing, True)
        p.fillRect(self.rect(), BG)

        w, h = self.width(), self.height()
        ML, MR, MT, MB = 90, 20, 24, 30
        gw = w - ML - MR
        gh = h - MT - MB

        p.setPen(QtGui.QPen(GRID, 1))
        p.setOpacity(1.0)
        for i in range(5):
            y = MT + int(i * gh / 4)
            p.drawLine(ML, y, ML + gw, y)
        for i in range(7):
            x = ML + int(i * gw / 6)
            p.drawLine(x, MT, x, MT + gh)

        series = self._get_series()

        p.setFont(HackerFont.mono(9))
        p.setPen(QtGui.QPen(PHOSPHOR_DIM))
        win_label = next((k for k, v in self.WINDOWS.items() if v == self._window), f"{self._window}s")
        p.drawText(ML + 4, 16, f"BANDWIDTH HISTORY  /  WINDOW: {win_label}  /  IFACE: {self._selected_iface}")
        p.setPen(QtGui.QPen(PHOSPHOR))
        p.drawText(w - 120, 16, "▬ RX")
        p.setPen(QtGui.QPen(AMBER))
        p.drawText(w - 70, 16, "▬ TX")

        if not series:
            p.setPen(QtGui.QPen(PHOSPHOR_DIM))
            p.setFont(HackerFont.mono(11))
            p.drawText(ML + gw // 2 - 70, MT + gh // 2 + 6, "ACCUMULATING DATA...")
            return

        max_val = max(max(rx, tx) for _, rx, tx in series) * 1.1
        max_val = max(1.0, max_val)

        p.setFont(HackerFont.mono(8))
        for i in range(5):
            val = max_val * (4 - i) / 4
            y = MT + int(i * gh / 4)
            p.setPen(QtGui.QPen(PHOSPHOR_DIM))
            p.drawText(2, y - 5, ML - 6, 14,
                       Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter,
                       human_bps(val))

        now_ts = time.time()
        start_ts = now_ts - self._window
        for i in range(7):
            frac = i / 6.0
            ts_lbl = start_ts + frac * self._window
            x = ML + int(frac * gw)
            lbl = time.strftime("%H:%M", time.localtime(ts_lbl))
            p.setPen(QtGui.QPen(PHOSPHOR_DIM))
            p.drawText(x - 20, MT + gh + 4, 40, MB - 4,
                       Qt.AlignmentFlag.AlignHCenter | Qt.AlignmentFlag.AlignTop, lbl)

        def to_pt(ts, val):
            xf = (ts - start_ts) / self._window if self._window else 0.5
            yf = 1.0 - clamp(val / max_val, 0.0, 1.0)
            return QtCore.QPointF(ML + xf * gw, MT + yf * gh)

        if len(series) > 1:
            rx_poly = QtGui.QPolygonF([to_pt(ts, rx) for ts, rx, _ in series])
            p.setPen(QtGui.QPen(PHOSPHOR, 2))
            p.setOpacity(0.85)
            p.drawPolyline(rx_poly)

            tx_poly = QtGui.QPolygonF([to_pt(ts, tx) for ts, _, tx in series])
            p.setPen(QtGui.QPen(AMBER, 2))
            p.setOpacity(0.75)
            p.drawPolyline(tx_poly)

        p.setOpacity(1.0)


class ConsoleLog(QtWidgets.QPlainTextEdit):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setReadOnly(True)
        self.setMaximumBlockCount(5000)
        self.setFrameShape(QtWidgets.QFrame.Shape.NoFrame)
        self.setFont(HackerFont.mono(10))
        self.setStyleSheet(
            "QPlainTextEdit { background: #050a06; color: #00ff66; selection-background-color: #0b2a12; }"
        )

    def push(self, msg: str):
        ts = time.strftime("%H:%M:%S")
        self.appendPlainText(f"{ts} {msg}")


class StateBar(QtWidgets.QWidget):
    """Stacked histogram of TCP connection states.

    psutil returns a status for every socket and the app used to throw it
    away, yet it is the one field that says whether the network is healthy:
    SYN_SENT means connects are not completing, CLOSE_WAIT means somebody is
    not closing their sockets."""

    ORDER = ["ESTABLISHED", "SYN_SENT", "SYN_RECV", "FIN_WAIT1", "FIN_WAIT2",
             "TIME_WAIT", "CLOSE_WAIT", "LAST_ACK", "CLOSING", "LISTEN"]

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setFixedHeight(46)
        self._counts: Dict[str, int] = {}

    def set_counts(self, counts: Dict[str, int]):
        self._counts = dict(counts or {})
        self.update()

    def ordered(self) -> List[Tuple[str, int]]:
        """Known states in protocol order first, then anything unexpected."""
        known = [(s, self._counts[s]) for s in self.ORDER if self._counts.get(s)]
        extra = sorted((s, n) for s, n in self._counts.items()
                       if n and s not in self.ORDER)
        return known + extra

    def paintEvent(self, e):
        p = QtGui.QPainter(self)
        p.fillRect(self.rect(), BG)
        p.setFont(HackerFont.mono(9))

        rows = self.ordered()
        total = sum(n for _, n in rows)
        w, h = self.width(), self.height()
        bar_h = 12

        p.setPen(QtGui.QPen(PHOSPHOR_DIM))
        if not total:
            p.drawText(2, 12, "SOCKET STATES: —")
            return
        p.drawText(2, 12, f"SOCKET STATES ({total} sockets)")

        x = 0.0
        for state, n in rows:
            seg = (n / total) * w
            colour = state_color(state)
            p.fillRect(QtCore.QRectF(x, 18, max(1.0, seg - 1), bar_h), colour)
            x += seg

        legend = "  ".join(f"{s} {n}" for s, n in rows)
        p.setPen(QtGui.QPen(PHOSPHOR_DIM))
        p.drawText(QtCore.QRectF(2, 32, w - 4, 14),
                   int(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter),
                   legend)


class RollupPanel(QtWidgets.QWidget):
    """Top-N bar list — the cheapest analytics available, since every value it
    draws is already in the contact table."""

    #: the label of a bar the user clicked
    rowActivated = QtCore.pyqtSignal(str)

    # Painting and hit-testing have to agree about where the rows are, so
    # both read these rather than each carrying its own copy of 26/15/12.
    ROW_TOP = 26
    ROW_STEP = 15
    ROW_H = 12

    def __init__(self, title: str, parent=None):
        super().__init__(parent)
        self.title = title
        self._rows: List[Tuple[str, int]] = []
        self._fmt = str
        self.setMinimumHeight(90)
        self.setCursor(Qt.CursorShape.PointingHandCursor)
        self.setToolTip("Click a row to filter the contact table by it")

    def set_title(self, title: str):
        self.title = title
        self.update()

    def set_rows(self, rows: List[Tuple[str, int]], value_fmt=None):
        """`value_fmt` renders the number beside each bar — counts by default,
        but the same panel also has to say "12.3 MB"."""
        self._rows = list(rows or [])
        self._fmt = value_fmt or str
        self.update()

    def paintEvent(self, e):
        p = QtGui.QPainter(self)
        p.fillRect(self.rect(), BG)
        p.setPen(QtGui.QPen(GRID))
        p.drawRect(self.rect().adjusted(0, 0, -1, -1))

        p.setFont(HackerFont.mono(9, bold=True))
        p.setPen(QtGui.QPen(PHOSPHOR))
        p.drawText(8, 16, self.title)

        p.setFont(HackerFont.mono(9))
        if not self._rows:
            p.setPen(QtGui.QPen(PHOSPHOR_DIM))
            p.drawText(8, 34, "no data yet")
            return

        top = max(n for _, n in self._rows)
        y = self.ROW_TOP
        w = self.width()
        for name, n in self._rows:
            if y + self.ROW_H + 2 > self.height():
                break
            frac = n / top if top else 0.0
            p.fillRect(QtCore.QRectF(8, y, max(1.0, frac * (w - 16)), 12),
                       QtGui.QColor(0, 170, 68, 90))
            p.setPen(QtGui.QPen(PHOSPHOR))
            p.drawText(QtCore.QRectF(12, y, w - 100, 12),
                       int(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter),
                       name)
            p.setPen(QtGui.QPen(AMBER))
            p.drawText(QtCore.QRectF(w - 88, y, 80, self.ROW_H),
                       int(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter),
                       self._fmt(n))
            y += self.ROW_STEP

    def row_at(self, pos: QtCore.QPoint) -> Optional[str]:
        """The label of the bar under a point, or None."""
        index = (pos.y() - self.ROW_TOP) // self.ROW_STEP
        if index < 0 or index >= len(self._rows):
            return None
        if (pos.y() - self.ROW_TOP) % self.ROW_STEP > self.ROW_H:
            return None  # the gap between bars is not a bar
        return self._rows[int(index)][0]

    def mousePressEvent(self, e):
        name = self.row_at(e.pos())
        if name:
            self.rowActivated.emit(name)
        super().mousePressEvent(e)


class MonitoringHealthIndicator(QtWidgets.QLabel):
    """Socket-monitor freshness, independent of frozen views and wall-clock changes."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setTextFormat(Qt.TextFormat.PlainText)
        self.setWordWrap(True)
        self.setFont(HackerFont.mono(9))
        self.started = time.monotonic()
        self.last_success = None
        self.last_success_wall = None
        self.error = ""
        self.stats = None
        self.interval = 3.0
        self.refresh()
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(1000)

    def record_success(self, stats: dict):
        self.last_success = time.monotonic()
        self.last_success_wall = time.time()
        self.stats = dict(stats)
        self.error = ""
        self.refresh()

    def record_failure(self, error: str):
        self.error = error
        self.refresh()

    def refresh(self, interval: Optional[float] = None):
        if interval is not None:
            self.interval = interval
        # Allow two scan intervals plus the bounded ss sampling overhead.
        threshold = max(10.0, 2 * self.interval + ProcTrafficSampler.TIMEOUT)
        now = time.monotonic()
        age = max(0.0, now - (self.last_success if self.last_success is not None
                              else self.started))
        stale = age > threshold
        if self.error:
            state, colour = "ERROR — data stale", RED
        elif stale:
            state, colour = "STALE — scan overdue", AMBER
        elif self.last_success is None:
            state, colour = "STARTING — waiting for first scan", AMBER
        elif self.stats.get("unattributed", 0):
            state, colour = "LIVE — limited attribution", AMBER
        else:
            state, colour = "LIVE", PHOSPHOR

        last = "last success: never"
        if self.last_success is not None:
            last = (f"last success: {time.strftime('%H:%M:%S', time.localtime(self.last_success_wall))}"
                    f" ({int(age)}s ago)")
        coverage = "process attribution: unknown"
        if self.stats is not None:
            total = int(self.stats.get("remote", 0))
            missing = int(self.stats.get("unattributed", 0))
            coverage = (f"process attribution: {total - missing}/{total} observed remote sockets"
                        if total else "process attribution: no remote sockets observed")
            coverage += " · elevated" if self.stats.get("elevated") else " · current-user permissions"
        self.setText(f"MONITOR: {state}  |  {last}  |  {coverage}")
        self.setStyleSheet(f"color: {colour.name()}; padding: 4px;")
        detail = (f"Socket data is stale after {threshold:g}s without a successful scan.\n"
                  "Attribution covers observed remote sockets only; it does not prove all sockets are visible.\n"
                  "Missing owners can result from permissions or processes exiting.\n"
                  "Health stays live while the view is frozen.")
        if self.error:
            detail += f"\nLast scan error: {self.error}"
        self.setToolTip(detail)
