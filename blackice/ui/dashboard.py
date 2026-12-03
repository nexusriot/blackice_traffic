"""The BLACK ICE tab."""
import collections
from typing import Dict

import psutil
from PyQt6 import QtCore, QtGui, QtWidgets

from blackice import APP_BUILD, APP_VERSION
from blackice.util.fmt import human_bps, human_bytes
from blackice.util.net import is_loopback_nic, is_virtual_nic
from blackice.ui.theme import BG, FX_LEVELS, HackerFont, _hacker_button, is_compact
from blackice.ui.widgets import ConsoleLog, MatrixRain, Oscilloscope, ScanlinesOverlay, StateBar


class BlackIceDashboard(QtWidgets.QWidget):
    STATUS_BASE = "MODE: SOCKET TABLE (psutil) — NO PACKET CAPTURE, NO FILTERING"

    #: seconds between socket scans, offered in the SCAN combo
    SCAN_INTERVALS = (1.0, 3.0, 5.0, 10.0, 30.0)

    snapshotRequested = QtCore.pyqtSignal()
    configToggled = QtCore.pyqtSignal(bool)
    historyToggled = QtCore.pyqtSignal(bool)
    hideVirtualToggled = QtCore.pyqtSignal(bool)
    fxChanged = QtCore.pyqtSignal(str)
    freezeToggled = QtCore.pyqtSignal(bool)
    scanIntervalChanged = QtCore.pyqtSignal(float)
    trayToggled = QtCore.pyqtSignal(bool)

    def __init__(self):
        super().__init__()
        self.compact = is_compact()

        self.setAutoFillBackground(True)
        pal = self.palette()
        pal.setColor(QtGui.QPalette.ColorRole.Window, BG)
        self.setPalette(pal)

        self.matrix = MatrixRain(self)
        self.scan = ScanlinesOverlay(self)

        self.title = QtWidgets.QLabel("BLACK ICE  — TRAFFIC SENTINEL")
        self.version = QtWidgets.QLabel(f"v{APP_VERSION} · {APP_BUILD}")
        self.version.setFont(HackerFont.mono(9))
        self.version.setStyleSheet("color:#00aa44;")
        self.title.setFont(HackerFont.mono(12 if self.compact else 16, bold=True))
        self.title.setStyleSheet("color: #00ff66; letter-spacing: 1px;")

        # What this line used to claim — "PASSIVE SNIFF", "SHIELD: SYN-FILTER
        # (SIM)" — the app does not do: it reads the kernel socket table and
        # filters nothing. Flavour text that overstates a security tool's
        # reach is the one kind this tool should not ship, so the line now
        # reports the capabilities actually loaded.
        self.sub = QtWidgets.QLabel(self.STATUS_BASE)
        self.sub.setFont(HackerFont.mono(10))
        self.sub.setStyleSheet("color: #00aa44;")
        self.sub.setWordWrap(True)
        self.sub.setMinimumWidth(0)
        if self.compact:
            self.sub.setFont(HackerFont.mono(8))
        self._status: "collections.OrderedDict[str, str]" = collections.OrderedDict()

        self.scope = Oscilloscope(self)

        self.iface = QtWidgets.QComboBox()
        self.iface.setFont(HackerFont.mono(10))
        self.iface.setStyleSheet(
            "QComboBox { background: #07100a; color:#00ff66; border: 1px solid #0b2a12; padding: 4px; }"
            "QAbstractItemView { background: #07100a; color:#00ff66; selection-background-color:#0b2a12; }"
        )

        self.rx_lbl = QtWidgets.QLabel("RX: 0 b/s")
        self.tx_lbl = QtWidgets.QLabel("TX: 0 b/s")
        _mf = 10 if self.compact else 12
        self.rx_lbl.setFont(HackerFont.mono(_mf, bold=True))
        self.tx_lbl.setFont(HackerFont.mono(_mf, bold=True))
        self.rx_lbl.setStyleSheet("color: #00ff66;")
        self.tx_lbl.setStyleSheet("color: #ffcc33;")
        # Reserve the widest reading up front. Without it the label is sized by
        # whatever string it last held, so growing "0 b/s" into "100.0 Kb/s"
        # clips the final glyph until the next layout pass — and the TX meter
        # jumps sideways every time RX changes magnitude.
        _meter_w = QtGui.QFontMetrics(self.rx_lbl.font()).horizontalAdvance(
            "RX: 000.0 Mb/s") + 12
        self.rx_lbl.setMinimumWidth(_meter_w)
        self.tx_lbl.setMinimumWidth(_meter_w)

        self.totals_lbl = QtWidgets.QLabel("TOTALS: RX 0 B  |  TX 0 B")
        self.totals_lbl.setFont(HackerFont.mono(10))
        self.totals_lbl.setStyleSheet("color: #00aa44;")

        self.snapshot_btn = _hacker_button("◉ SNAPSHOT")
        self.snapshot_btn.clicked.connect(self.snapshotRequested.emit)

        self.config_btn = _hacker_button("▣ SAVE CONFIG", checkable=True)
        self.config_btn.setToolTip(
            "Remember window geometry, layout, selected tab and view state between runs"
        )
        self.config_btn.toggled.connect(self.configToggled.emit)

        self.tray_btn = _hacker_button("▭ TRAY", checkable=True)
        self.tray_btn.setToolTip(
            "Keep watching when the window is closed.\n"
            "A sentinel that stops when you close it is not a sentinel.")
        self.tray_btn.toggled.connect(self.trayToggled.emit)

        self.freeze_btn = _hacker_button("⏸ FREEZE", checkable=True)
        self.freeze_btn.setToolTip(
            "Hold the tables, graphs and map still so you can read them.\n"
            "Scanning, recording, the detectors, findings and the event log\n"
            "carry on underneath.")
        self.freeze_btn.toggled.connect(self.freezeToggled.emit)

        self.scan_combo = QtWidgets.QComboBox()
        self.scan_combo.setFont(HackerFont.mono(9))
        for secs in self.SCAN_INTERVALS:
            self.scan_combo.addItem(f"{secs:g}s", secs)
        self.scan_combo.setCurrentIndex(self.SCAN_INTERVALS.index(3.0))
        self.scan_combo.setToolTip(
            "How often the socket table is read. Every scan walks /proc, so a\n"
            "longer interval is cheaper on a busy host or a battery.")
        self.scan_combo.setStyleSheet(
            "QComboBox { background: #07100a; color:#00aa44; border: 1px solid #0b2a12; padding: 2px; }"
            "QAbstractItemView { background: #07100a; color:#00ff66; selection-background-color:#0b2a12; }")
        self.scan_combo.currentIndexChanged.connect(
            lambda _i: self.scanIntervalChanged.emit(self.scan_interval()))

        self.history_btn = _hacker_button("▤ HISTORY", checkable=True)
        self.history_btn.setToolTip(
            "Record contacts and bandwidth to a local database so they survive a restart"
        )
        self.history_btn.toggled.connect(self.historyToggled.emit)

        self.hide_virtual = QtWidgets.QCheckBox("HIDE VIRT" if self.compact else "HIDE VIRTUAL NICS")
        self.hide_virtual.setFont(HackerFont.mono(9))
        self.hide_virtual.setToolTip(
            "Exclude docker/veth/bridge/tunnel interfaces, whose bytes are usually\n"
            "also counted on the physical NIC they ride over"
        )
        self.hide_virtual.setStyleSheet("QCheckBox { color:#00aa44; }")
        self.hide_virtual.toggled.connect(self.hideVirtualToggled.emit)

        self.fx_combo = QtWidgets.QComboBox()
        self.fx_combo.setFont(HackerFont.mono(9))
        self.fx_combo.addItems(FX_LEVELS)
        self.fx_combo.setCurrentText("FULL")
        self.fx_combo.setToolTip("Matrix rain and scanline intensity")
        self.fx_combo.setStyleSheet(
            "QComboBox { background: #07100a; color:#00aa44; border: 1px solid #0b2a12; padding: 2px; }"
            "QAbstractItemView { background: #07100a; color:#00ff66; selection-background-color:#0b2a12; }"
        )
        self.fx_combo.currentTextChanged.connect(self._on_fx_changed)

        self.alert_lbl = QtWidgets.QLabel("")
        self.alert_lbl.setFont(HackerFont.mono(11, bold=True))
        self.alert_lbl.setStyleSheet(
            "QLabel { color:#ff3355; background:#1a0509; border:1px solid #ff3355; padding:4px; }"
        )
        self.alert_lbl.setVisible(False)

        self.states = StateBar(self)

        self.log = ConsoleLog()

        top = QtWidgets.QHBoxLayout()
        # On a small panel the controls do not fit on one line, so the
        # toggles drop to a second row instead of forcing the window wider.
        top2 = QtWidgets.QHBoxLayout() if self.compact else top
        top.addWidget(self.title)
        top.addSpacing(12)
        top.addWidget(self.version)
        top.addStretch(1)
        iface_lbl = QtWidgets.QLabel("INTERFACE:")
        iface_lbl.setFont(HackerFont.mono(10))
        iface_lbl.setStyleSheet("color:#00aa44;")
        top.addWidget(iface_lbl)
        top.addWidget(self.iface)
        top.addWidget(self.hide_virtual)
        top.addSpacing(8)
        fx_lbl = QtWidgets.QLabel("FX:")
        fx_lbl.setFont(HackerFont.mono(9))
        fx_lbl.setStyleSheet("color:#00aa44;")
        top.addWidget(fx_lbl)
        top.addWidget(self.fx_combo)
        top.addSpacing(8)
        scan_lbl = QtWidgets.QLabel("SCAN:")
        scan_lbl.setFont(HackerFont.mono(9))
        scan_lbl.setStyleSheet("color:#00aa44;")
        top.addWidget(scan_lbl)
        top.addWidget(self.scan_combo)
        top.addSpacing(12)
        if self.compact:
            top2.addStretch(1)
        top2.addWidget(self.freeze_btn)
        top2.addWidget(self.tray_btn)
        top2.addWidget(self.config_btn)
        top2.addWidget(self.history_btn)
        top2.addWidget(self.snapshot_btn)

        meters = QtWidgets.QHBoxLayout()
        meters.addWidget(self.rx_lbl)
        meters.addSpacing(8 if self.compact else 20)
        meters.addWidget(self.tx_lbl)
        meters.addStretch(1)
        meters.addWidget(self.totals_lbl)

        layout = QtWidgets.QVBoxLayout(self)
        m = 6 if self.compact else 12
        layout.setContentsMargins(m, m, m, m)
        layout.setSpacing(3 if self.compact else 6)
        layout.addLayout(top)
        if self.compact:
            layout.addLayout(top2)
        layout.addWidget(self.sub)
        layout.addWidget(self.alert_lbl)
        layout.addSpacing(0 if self.compact else 6)
        layout.addLayout(meters)
        layout.addWidget(self.scope, 1)
        layout.addWidget(self.states)
        ev_lbl = QtWidgets.QLabel("EVENT LOG:")
        ev_lbl.setFont(HackerFont.mono(10))
        ev_lbl.setStyleSheet("color:#00aa44;")
        layout.addWidget(ev_lbl)
        layout.addWidget(self.log, 1)

        self._last_snap = {}
        self._populate_ifaces()
        # A switch changes which NIC the waveform describes, so the retained
        # samples (and the derived scale) must not carry over.
        self.iface.currentTextChanged.connect(self._on_iface_changed)

    def _populate_ifaces(self):
        self.iface.clear()
        nics = list(psutil.net_io_counters(pernic=True).keys())
        self.iface.addItem("ALL")
        for n in nics:
            self.iface.addItem(n)

    def set_config_enabled(self, on: bool):
        """Reflect the stored flag without re-emitting configToggled."""
        self.config_btn.blockSignals(True)
        self.config_btn.setChecked(bool(on))
        self.config_btn.blockSignals(False)

    def set_history_enabled(self, on: bool):
        self.history_btn.blockSignals(True)
        self.history_btn.setChecked(bool(on))
        self.history_btn.blockSignals(False)

    def set_tray_enabled(self, on: bool):
        self.tray_btn.blockSignals(True)
        self.tray_btn.setChecked(bool(on))
        self.tray_btn.blockSignals(False)

    def _on_fx_changed(self, level: str):
        self.set_fx_level(level)
        self.fxChanged.emit(level)

    def set_fx_level(self, level: str):
        """Apply an intensity without re-emitting fxChanged (restore path)."""
        if self.fx_combo.currentText() != level:
            self.fx_combo.blockSignals(True)
            self.fx_combo.setCurrentText(level)
            self.fx_combo.blockSignals(False)
        self.matrix.set_intensity(level)
        self.scan.set_intensity(level)
        if self.matrix.isVisible():
            self._raise_fx()

    def _raise_fx(self):
        # The overlays are constructed before the layout widgets, so without
        # this they end up *behind* the content and the CRT effect is only
        # visible in the margins.
        self.matrix.raise_()
        self.scan.raise_()

    def set_status(self, key: str, value: str):
        """Append or update one capability reading on the status line."""
        self._status[key] = value
        parts = [self.STATUS_BASE] + [f"{k}: {v}" for k, v in self._status.items()]
        self.sub.setText("  |  ".join(parts))

    def scan_interval(self) -> float:
        value = self.scan_combo.currentData()
        return float(value) if value else 3.0

    def set_scan_interval(self, secs: float):
        """Apply a stored interval without re-emitting scanIntervalChanged."""
        index = self.scan_combo.findData(float(secs))
        if index < 0:
            return
        self.scan_combo.blockSignals(True)
        self.scan_combo.setCurrentIndex(index)
        self.scan_combo.blockSignals(False)

    def set_states(self, counts: Dict[str, int]):
        self.states.set_counts(counts)

    def set_alert(self, text: str):
        self.alert_lbl.setText(text)
        self.alert_lbl.setVisible(bool(text))

    def _on_iface_changed(self, _name: str):
        self.scope.reset()
        self.rx_lbl.setText("RX: 0 b/s")
        self.tx_lbl.setText("TX: 0 b/s")

    def resizeEvent(self, e):
        self.matrix.setGeometry(self.rect())
        self.scan.setGeometry(self.rect())
        self._raise_fx()
        super().resizeEvent(e)

    def showEvent(self, e):
        super().showEvent(e)
        self._raise_fx()

    def set_fx_running(self, run: bool):
        self.matrix.set_running(run)
        self.scan.set_running(run)

    def set_event(self, msg: str):
        self.log.push(msg)

    def update_traffic(self, snap: dict):
        self._last_snap = snap
        sel = self.iface.currentText()
        if sel == "ALL":
            rx = snap.get("_totals", {}).get("rx_bps", 0.0)
            tx = snap.get("_totals", {}).get("tx_bps", 0.0)
            self.scope.push(rx, tx)
            self.rx_lbl.setText(f"RX: {human_bps(rx)}")
            self.tx_lbl.setText(f"TX: {human_bps(tx)}")
            skip_virtual = self.hide_virtual.isChecked()
            nics = [(k, v) for k, v in snap.items()
                    if k != "_totals" and not is_loopback_nic(k)
                    and not (skip_virtual and is_virtual_nic(k))]
            rx_total = sum(v.get("rx_total", 0) for _, v in nics)
            tx_total = sum(v.get("tx_total", 0) for _, v in nics)
            self.totals_lbl.setText(f"TOTALS: RX {human_bytes(rx_total)}  |  TX {human_bytes(tx_total)}")
        else:
            v = snap.get(sel)
            if not v:
                # No counters for the selected NIC this tick (it just appeared
                # or went away). Keep the user's selection — _ui_tick rebuilds
                # the combo when the NIC set actually changes.
                return
            rx = v["rx_bps"]; tx = v["tx_bps"]
            self.scope.push(rx, tx)
            self.rx_lbl.setText(f"RX: {human_bps(rx)}")
            self.tx_lbl.setText(f"TX: {human_bps(tx)}")
            self.totals_lbl.setText(
                f"{sel}: RX {human_bytes(v['rx_total'])}  |  TX {human_bytes(v['tx_total'])}  |  PKTS {v['pkts_in']}/{v['pkts_out']}"
            )
