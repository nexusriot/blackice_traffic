"""The STATS tab."""
import time
from typing import Dict, List, Tuple

import psutil
from PyQt6 import QtCore, QtGui, QtWidgets

from blackice.core.rollup import rollup_counts
from blackice.util.fmt import human_bps, human_bytes
from blackice.ui.theme import BG, HackerFont, _hacker_button
from blackice.ui.widgets import HistoryGraph, RollupPanel


class StatsTab(QtWidgets.QWidget):
    """Bandwidth history analytics with configurable time window."""

    TALKERS_BY_COUNT = "TOP TALKERS — ENDPOINTS PER PROCESS"
    TALKERS_BY_BYTES = "TOP TALKERS — TCP BYTES PER PROCESS (RX+TX)"

    snapshotRequested = QtCore.pyqtSignal()
    #: (what kind of value, the value) — a rollup row the user clicked
    drillDown = QtCore.pyqtSignal(str, str)

    def __init__(self):
        super().__init__()

        self.setAutoFillBackground(True)
        pal = self.palette()
        pal.setColor(QtGui.QPalette.ColorRole.Window, BG)
        self.setPalette(pal)

        self.title = QtWidgets.QLabel("BANDWIDTH HISTORY — TIME-SERIES ANALYTICS")
        self.title.setFont(HackerFont.mono(14, bold=True))
        self.title.setStyleSheet("color:#00ff66;")

        self.graph = HistoryGraph()

        self.iface_combo = QtWidgets.QComboBox()
        self.iface_combo.setFont(HackerFont.mono(10))
        self.iface_combo.setStyleSheet(
            "QComboBox { background: #07100a; color:#00ff66; border: 1px solid #0b2a12; padding: 4px; }"
            "QAbstractItemView { background: #07100a; color:#00ff66; selection-background-color:#0b2a12; }"
        )
        self.iface_combo.addItem("ALL")
        for n in psutil.net_io_counters(pernic=True):
            self.iface_combo.addItem(n)
        self.iface_combo.currentTextChanged.connect(self.graph.set_iface)

        self.snapshot_btn = _hacker_button("◉ SNAPSHOT")
        self.snapshot_btn.clicked.connect(self.snapshotRequested.emit)

        self._win_group = QtWidgets.QButtonGroup(self)
        self.win_buttons: Dict[int, QtWidgets.QRadioButton] = {}
        win_row = QtWidgets.QHBoxLayout()
        for lbl_text, secs in HistoryGraph.WINDOWS.items():
            rb = QtWidgets.QRadioButton(lbl_text)
            rb.setFont(HackerFont.mono(10))
            rb.setStyleSheet(
                "QRadioButton { color:#00aa44; }"
                "QRadioButton::checked { color:#00ff66; }"
            )
            if lbl_text == "5 MIN":
                rb.setChecked(True)
            rb.toggled.connect(lambda checked, s=secs: checked and self.graph.set_window(s))
            self._win_group.addButton(rb)
            self.win_buttons[secs] = rb
            win_row.addWidget(rb)
        win_row.addStretch(1)

        self.geo_panel = RollupPanel("TOP COUNTRIES — CONTACTS")
        self.asn_panel = RollupPanel("TOP NETWORKS — CONTACTS PER ASN")
        # Real bytes when the kernel will tell us (see ProcTrafficSampler),
        # endpoint counts when it will not. The title always says which.
        self.proc_panel = RollupPanel(self.TALKERS_BY_COUNT)
        self._proc_bytes: List[Tuple[str, int]] = []

        # Reading a name off a chart and retyping it into a filter box is
        # work the chart can do itself.
        for field, panel in (("country", self.geo_panel), ("asn", self.asn_panel),
                             ("process", self.proc_panel)):
            panel.rowActivated.connect(
                lambda value, f=field: self.drillDown.emit(f, value))

        self.rx_peak_lbl = QtWidgets.QLabel("RX PEAK: —")
        self.rx_avg_lbl  = QtWidgets.QLabel("RX AVG:  —")
        self.tx_peak_lbl = QtWidgets.QLabel("TX PEAK: —")
        self.tx_avg_lbl  = QtWidgets.QLabel("TX AVG:  —")
        for lbl in (self.rx_peak_lbl, self.rx_avg_lbl):
            lbl.setFont(HackerFont.mono(11))
            lbl.setStyleSheet("color:#00ff66;")
        for lbl in (self.tx_peak_lbl, self.tx_avg_lbl):
            lbl.setFont(HackerFont.mono(11))
            lbl.setStyleSheet("color:#ffcc33;")

        top = QtWidgets.QHBoxLayout()
        top.addWidget(self.title)
        top.addStretch(1)
        iface_lbl = QtWidgets.QLabel("INTERFACE:")
        iface_lbl.setFont(HackerFont.mono(10))
        iface_lbl.setStyleSheet("color:#00aa44;")
        top.addWidget(iface_lbl)
        top.addWidget(self.iface_combo)
        top.addSpacing(12)
        top.addWidget(self.snapshot_btn)

        stats_row = QtWidgets.QHBoxLayout()
        stats_row.addWidget(self.rx_peak_lbl)
        stats_row.addSpacing(20)
        stats_row.addWidget(self.rx_avg_lbl)
        stats_row.addSpacing(30)
        stats_row.addWidget(self.tx_peak_lbl)
        stats_row.addSpacing(20)
        stats_row.addWidget(self.tx_avg_lbl)
        stats_row.addStretch(1)

        rollups = QtWidgets.QHBoxLayout()
        rollups.addWidget(self.geo_panel, 1)
        rollups.addWidget(self.asn_panel, 1)
        rollups.addWidget(self.proc_panel, 1)

        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(12, 12, 12, 12)
        layout.addLayout(top)
        layout.addLayout(win_row)
        layout.addWidget(self.graph, 2)
        layout.addLayout(stats_row)
        layout.addLayout(rollups, 1)

    def set_rollups(self, points: List[dict]):
        self.geo_panel.set_rows(rollup_counts(points, "country"))
        self.asn_panel.set_rows(rollup_counts(points, "asn"))
        if self._proc_bytes:
            self.proc_panel.set_title(self.TALKERS_BY_BYTES)
            self.proc_panel.set_rows(self._proc_bytes, value_fmt=human_bytes)
        else:
            self.proc_panel.set_title(self.TALKERS_BY_COUNT)
            self.proc_panel.set_rows(rollup_counts(points, "process"))

    def set_proc_io(self, totals: Dict[str, Tuple[int, int]], limit: int = 8):
        """Per-process byte totals from the kernel, busiest first."""
        rows = [(proc, rx + tx) for proc, (rx, tx) in (totals or {}).items()
                if rx + tx]
        self._proc_bytes = sorted(rows, key=lambda kv: (-kv[1], kv[0]))[:limit]
        if self._proc_bytes:
            self.proc_panel.set_title(self.TALKERS_BY_BYTES)
            self.proc_panel.set_rows(self._proc_bytes, value_fmt=human_bytes)

    def push_traffic(self, snap: dict):
        ts = time.time()
        self.graph.push(ts, snap)
        series = self.graph._get_series()
        if series:
            rx_vals = [rx for _, rx, _ in series]
            tx_vals = [tx for _, _, tx in series]
            n = len(rx_vals)
            self.rx_peak_lbl.setText(f"RX PEAK: {human_bps(max(rx_vals))}")
            self.tx_peak_lbl.setText(f"TX PEAK: {human_bps(max(tx_vals))}")
            self.rx_avg_lbl.setText(f"RX AVG:  {human_bps(sum(rx_vals) / n)}")
            self.tx_avg_lbl.setText(f"TX AVG:  {human_bps(sum(tx_vals) / n)}")
