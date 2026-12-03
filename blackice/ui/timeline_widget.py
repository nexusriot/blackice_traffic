"""Per-process swimlanes of recorded socket lifetimes, with bandwidth on top."""
import time
from typing import List, Optional, Tuple

from PyQt6 import QtCore, QtGui, QtWidgets
from PyQt6.QtCore import Qt

from blackice.core.rules import RuleSet
from blackice.core.timeline import nice_ticks
from blackice.util.fmt import _stamp, human_bps, human_duration
from blackice.util.net import is_privateish, port_service
from blackice.ui.theme import AMBER, BG, GRID, PHOSPHOR, PHOSPHOR_DIM, RED, HackerFont


class TimelineWidget(QtWidgets.QWidget):
    """What did each program do, and when.

    One lane per process (or binary, or network); one bar per observed
    socket lifetime. Wheel zooms the time axis around the cursor, drag pans,
    double-click resets. A bar whose end was never observed is drawn hollow:
    the app saw it last at that point and does not pretend to know more."""

    LABEL_W = 190
    AXIS_H = 26
    STRIP_H = 44
    ROW_H = 18
    BAR_H = 10

    barClicked = QtCore.pyqtSignal(dict)
    viewChanged = QtCore.pyqtSignal(float, float)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMouseTracking(True)
        self.lanes: List[dict] = []
        self.samples: List[Tuple[float, float, float]] = []
        self.rules = RuleSet()
        self.start = self.end = time.time()
        self.v0 = self.v1 = self.end
        self._drag: Optional[Tuple[float, float, float]] = None
        self._update_height()

    # ---- data -----------------------------------------------------------

    def set_rules(self, rules: RuleSet):
        self.rules = rules
        self.update()

    def set_data(self, lanes: List[dict], start: float, end: float,
                 samples: Optional[List[Tuple[float, float, float]]] = None,
                 keep_view: bool = False):
        self.lanes = list(lanes)
        self.samples = list(samples or [])
        changed = (start, end) != (self.start, self.end)
        self.start, self.end = float(start), float(max(end, start + 1))
        if not keep_view or changed:
            self.v0, self.v1 = self.start, self.end
        self._update_height()
        self.update()

    def _update_height(self):
        self.setMinimumHeight(self.AXIS_H + self.STRIP_H + max(1, len(self.lanes)) * self.ROW_H + 8)

    # ---- geometry -------------------------------------------------------

    def _plot_w(self) -> float:
        return max(10.0, self.width() - self.LABEL_W - 8)

    def x_of(self, t: float) -> float:
        span = max(1e-6, self.v1 - self.v0)
        return self.LABEL_W + (t - self.v0) / span * self._plot_w()

    def t_of(self, x: float) -> float:
        return self.v0 + (x - self.LABEL_W) / self._plot_w() * (self.v1 - self.v0)

    def lane_y(self, index: int) -> float:
        return self.AXIS_H + self.STRIP_H + index * self.ROW_H

    def bar_at(self, pos: QtCore.QPointF) -> Optional[dict]:
        if pos.x() < self.LABEL_W:
            return None
        index = int((pos.y() - self.AXIS_H - self.STRIP_H) // self.ROW_H)
        if not 0 <= index < len(self.lanes):
            return None
        t = self.t_of(pos.x())
        slack = 3 * (self.v1 - self.v0) / self._plot_w()  # 3px either side
        best = None
        for t0, t1, row in self.lanes[index]["bars"]:
            if t0 - slack <= t <= t1 + slack:
                best = row  # later bars are drawn on top; prefer them
        return best

    def colour_for(self, row: dict) -> QtGui.QColor:
        if self.rules.match(row):
            return RED
        if row.get("exe_flags"):
            return AMBER
        if is_privateish(str(row.get("ip", ""))):
            return PHOSPHOR_DIM
        return PHOSPHOR

    # ---- interaction ----------------------------------------------------

    def set_view(self, v0: float, v1: float):
        span = max(30.0, v1 - v0)
        full = self.end - self.start
        span = min(span, full)
        v0 = min(max(v0, self.start), self.end - span)
        self.v0, self.v1 = v0, v0 + span
        self.viewChanged.emit(self.v0, self.v1)
        self.update()

    def wheelEvent(self, e):
        if e.position().x() < self.LABEL_W:
            return super().wheelEvent(e)  # let the scroll area scroll lanes
        anchor = self.t_of(e.position().x())
        factor = 0.8 if e.angleDelta().y() > 0 else 1.25
        self.set_view(anchor - (anchor - self.v0) * factor, anchor + (self.v1 - anchor) * factor)
        e.accept()

    def mousePressEvent(self, e):
        if e.button() == Qt.MouseButton.LeftButton:
            self._drag = (e.position().x(), self.v0, self.v1)
            row = self.bar_at(e.position())
            if row is not None:
                self.barClicked.emit(row)

    def mouseMoveEvent(self, e):
        if self._drag is not None:
            x0, v0, v1 = self._drag
            dt = (e.position().x() - x0) / self._plot_w() * (v1 - v0)
            self.set_view(v0 - dt, v1 - dt)
            return
        row = self.bar_at(e.position())
        QtWidgets.QToolTip.showText(e.globalPosition().toPoint(), self.describe(row) if row else "", self)

    def mouseReleaseEvent(self, _e):
        self._drag = None

    def mouseDoubleClickEvent(self, _e):
        self.set_view(self.start, self.end)

    @staticmethod
    def describe(row: dict) -> str:
        t0 = float(row.get("first_seen") or 0)
        closed = row.get("closed_at")
        t1 = float(closed if closed is not None else row.get("last_seen") or t0)
        port = int(row.get("port", 0) or 0)
        svc = port_service(port)
        lines = [f"{str(row.get('proto', '')).upper()} {row.get('ip')}:{port}" + (f" ({svc})" if svc else ""),
                 f"{row.get('process') or '?'}  pid {row.get('pid') or '?'}",
                 f"{_stamp(t0)} → " + (_stamp(t1) if closed is not None else f"last seen {_stamp(t1)}"),
                 f"lasted {human_duration(t1 - t0)}" + ("" if closed is not None else " (end not observed)")]
        for field in ("host", "location", "asn", "executable"):
            if row.get(field):
                lines.append(str(row[field]))
        if row.get("exe_flags"):
            lines.append("binary: " + ", ".join(row["exe_flags"]))
        return "\n".join(lines)

    # ---- painting -------------------------------------------------------

    def paintEvent(self, _e):
        p = QtGui.QPainter(self)
        p.fillRect(self.rect(), BG)
        w, h = self.width(), self.height()
        left = self.LABEL_W
        p.setFont(HackerFont.mono(8))

        # time axis and grid
        p.setPen(QtGui.QPen(GRID, 1))
        span = self.v1 - self.v0
        fmt = "%H:%M" if span <= 2 * 86400 else "%m-%d %H:%M"
        for t in nice_ticks(self.v0, self.v1):
            x = self.x_of(t)
            p.setPen(QtGui.QPen(GRID, 1))
            p.drawLine(QtCore.QPointF(x, self.AXIS_H - 4), QtCore.QPointF(x, h))
            p.setPen(QtGui.QPen(PHOSPHOR_DIM))
            p.drawText(QtCore.QPointF(x + 3, self.AXIS_H - 8), time.strftime(fmt, time.localtime(t)))

        # bandwidth strip
        top = self.AXIS_H
        p.setPen(QtGui.QPen(GRID, 1))
        p.drawLine(QtCore.QPointF(left, top + self.STRIP_H - 2), QtCore.QPointF(w, top + self.STRIP_H - 2))
        p.setPen(QtGui.QPen(PHOSPHOR_DIM))
        p.drawText(QtCore.QRectF(4, top, left - 8, self.STRIP_H),
                   Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignLeft, "BANDWIDTH")
        visible = [s for s in self.samples if self.v0 <= s[0] <= self.v1]
        if len(visible) >= 2:
            peak = max(max(s[1], s[2]) for s in visible) or 1.0
            for idx, colour in ((1, PHOSPHOR), (2, AMBER)):
                poly = QtGui.QPolygonF([
                    QtCore.QPointF(self.x_of(s[0]),
                                   top + self.STRIP_H - 4 - (s[idx] / peak) * (self.STRIP_H - 8))
                    for s in visible])
                p.setPen(QtGui.QPen(colour, 1))
                p.drawPolyline(poly)
            p.setPen(QtGui.QPen(PHOSPHOR_DIM))
            p.drawText(QtCore.QPointF(left + 4, top + 10), f"peak {human_bps(peak)}  ▬ rx  ▬ tx")
        else:
            p.setPen(QtGui.QPen(GRID))
            p.drawText(QtCore.QPointF(left + 4, top + self.STRIP_H / 2 + 3),
                       "no bandwidth samples in this window")

        # lanes
        if not self.lanes:
            p.setPen(QtGui.QPen(PHOSPHOR_DIM))
            p.drawText(QtCore.QPointF(left + 4, self.lane_y(0) + 14),
                       "no recorded socket lifetimes in this window")
        for index, lane in enumerate(self.lanes):
            y = self.lane_y(index)
            if index % 2:
                p.fillRect(QtCore.QRectF(0, y, w, self.ROW_H), QtGui.QColor("#07100a"))
            p.setPen(QtGui.QPen(PHOSPHOR))
            label = f"{lane['label']}  ×{lane['count']}"
            metrics = QtGui.QFontMetrics(p.font())
            p.drawText(QtCore.QRectF(4, y, left - 8, self.ROW_H),
                       Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignLeft,
                       metrics.elidedText(label, Qt.TextElideMode.ElideMiddle, left - 8))
            bar_top = y + (self.ROW_H - self.BAR_H) / 2
            for t0, t1, row in lane["bars"]:
                if t1 < self.v0 or t0 > self.v1:
                    continue
                x0 = max(left, self.x_of(t0))
                x1 = min(w - 4, max(x0 + 2, self.x_of(t1)))
                colour = self.colour_for(row)
                rect = QtCore.QRectF(x0, bar_top, x1 - x0, self.BAR_H)
                if row.get("closed_at") is None:
                    fill = QtGui.QColor(colour)
                    fill.setAlpha(60)
                    p.fillRect(rect, fill)
                    p.setPen(QtGui.QPen(colour, 1))
                    p.drawRect(rect)
                else:
                    p.fillRect(rect, colour)
        p.setPen(QtGui.QPen(GRID, 1))
        p.drawLine(QtCore.QPointF(left - 2, 0), QtCore.QPointF(left - 2, h))
        p.end()
