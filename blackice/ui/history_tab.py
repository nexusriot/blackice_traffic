"""The HISTORY tab."""
import csv
import time
from typing import List, Optional

from PyQt6 import QtCore, QtGui, QtWidgets
from PyQt6.QtCore import Qt

from blackice.core.rules import RuleSet
from blackice.core.store import SessionStore
from blackice.core.timeline import WINDOWS, build_lanes
from blackice.util.fmt import _stamp, csv_safe, human_bytes, human_duration
from blackice.util.net import ip_sort_key, is_privateish, port_service
from blackice.ui.contacts_tab import ContactSortProxy
from blackice.ui.theme import BG, HackerFont, PHOSPHOR, PHOSPHOR_DIM, _hacker_button
from blackice.ui.timeline_widget import TimelineWidget


class HistoryTab(QtWidgets.QWidget):
    """What the history database already knows.

    SessionStore has recorded contacts since the toggle existed and exposed
    recent() to read them back, but nothing ever asked. Everything here is
    already on disk — this tab is the missing window onto it."""

    COLS = ["First Seen", "Last Seen", "Hits", "Proto", "IP", "Host",
            "Port/Svc", "Location", "Country", "ASN/Org", "Process", "RX", "TX"]
    (C_FIRST, C_LAST, C_HITS, C_PROTO, C_IP, C_HOST,
     C_PORT, C_LOCATION, C_COUNTRY, C_ASN, C_PROCESS, C_RX, C_TX) = range(13)

    IDENTITY_COLS = ["PID", "Executable", "Process Started", "Local Address",
                     "Local Port", "Lifecycle", "Closed Observed", "Connection ID"]

    LIMITS = (200, 500, 2000, 10000)

    VIEWS = ("TABLE", "TIMELINE")
    LANE_MODES = (("BY PROCESS", "process"), ("BY BINARY", "executable"), ("BY NETWORK", "asn"))
    #: most lifetimes the timeline reads per refresh
    TIMELINE_ROWS = 20000

    snapshotRequested = QtCore.pyqtSignal()
    csvExportRequested = QtCore.pyqtSignal()
    #: FORGET ALL went through: anything holding a copy of history must drop it
    forgotten = QtCore.pyqtSignal()

    def __init__(self, store: Optional["SessionStore"] = None):
        super().__init__()
        self.setAutoFillBackground(True)
        pal = self.palette()
        pal.setColor(QtGui.QPalette.ColorRole.Window, BG)
        self.setPalette(pal)
        self.store = store

        self.title = QtWidgets.QLabel("RECORDED HISTORY — CONTACTS THAT SURVIVED A RESTART")
        self.title.setFont(HackerFont.mono(14, bold=True))
        self.title.setStyleSheet("color:#00ff66;")

        self.summary = QtWidgets.QLabel("—")
        self.summary.setFont(HackerFont.mono(10))
        self.summary.setStyleSheet("color:#00aa44;")

        self.filter_edit = QtWidgets.QLineEdit()
        self.filter_edit.setPlaceholderText("filter: ip / host / country / process ...")
        self.filter_edit.setFont(HackerFont.mono(10))
        self.filter_edit.setStyleSheet(
            "QLineEdit { background:#07100a; color:#00ff66; border:1px solid #0b2a12; padding:4px; }"
        )

        self.limit_combo = QtWidgets.QComboBox()
        self.limit_combo.setFont(HackerFont.mono(9))
        self.limit_combo.addItems([f"LAST {n}" for n in self.LIMITS])
        self.limit_combo.setStyleSheet(
            "QComboBox { background: #07100a; color:#00aa44; border: 1px solid #0b2a12; padding: 2px; }"
            "QAbstractItemView { background: #07100a; color:#00ff66; selection-background-color:#0b2a12; }"
        )

        self.identity_mode = QtWidgets.QCheckBox("CONNECTION LIFECYCLES")
        self.identity_mode.setFont(HackerFont.mono(9))
        self.identity_mode.setStyleSheet("QCheckBox { color:#00ff66; }")
        self.identity_mode.setToolTip("Separate socket lifetimes and process identities. Only recorded while HISTORY is on.")
        self.identity_mode.toggled.connect(lambda _on: self.refresh())

        combo_css = (
            "QComboBox { background: #07100a; color:#00aa44; border: 1px solid #0b2a12; padding: 2px; }"
            "QAbstractItemView { background: #07100a; color:#00ff66; selection-background-color:#0b2a12; }")
        self.view_combo = QtWidgets.QComboBox()
        self.view_combo.setFont(HackerFont.mono(9))
        self.view_combo.addItems(self.VIEWS)
        self.view_combo.setStyleSheet(combo_css)
        self.view_combo.setToolTip("TABLE lists records; TIMELINE draws socket lifetimes per program over time")
        self.window_combo = QtWidgets.QComboBox()
        self.window_combo.setFont(HackerFont.mono(9))
        self.window_combo.addItems([f"LAST {label}" for label, _s in WINDOWS])
        self.window_combo.setCurrentIndex(2)
        self.window_combo.setStyleSheet(combo_css)
        self.lanes_combo = QtWidgets.QComboBox()
        self.lanes_combo.setFont(HackerFont.mono(9))
        self.lanes_combo.addItems([label for label, _k in self.LANE_MODES])
        self.lanes_combo.setStyleSheet(combo_css)

        self.timeline = TimelineWidget()
        self.timeline.barClicked.connect(self._on_bar_clicked)
        self.timeline_scroll = QtWidgets.QScrollArea()
        self.timeline_scroll.setWidgetResizable(True)
        self.timeline_scroll.setWidget(self.timeline)
        self.timeline_scroll.setStyleSheet("QScrollArea { border:1px solid #0b2a12; background:#050a06; }")
        self.detail = QtWidgets.QLabel("click a bar for details · wheel zooms time, drag pans, double-click resets")
        self.detail.setFont(HackerFont.mono(9))
        self.detail.setStyleSheet("color:#00aa44;")
        self.detail.setWordWrap(True)
        self.detail.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)

        self.refresh_btn = _hacker_button("↻ REFRESH")
        self.export_btn = _hacker_button("⤓ EXPORT CSV")
        self.forget_btn = _hacker_button("⌫ FORGET ALL")
        self.forget_btn.setToolTip("Delete every recorded contact and bandwidth sample")
        self.snapshot_btn = _hacker_button("◉ SNAPSHOT")

        self.model = QtGui.QStandardItemModel(0, len(self.COLS), self)
        self.model.setHorizontalHeaderLabels(self.COLS)
        self.proxy = ContactSortProxy(self)
        self.proxy.setSourceModel(self.model)
        self.proxy.setFilterCaseSensitivity(Qt.CaseSensitivity.CaseInsensitive)
        self.proxy.setFilterKeyColumn(-1)

        self.view = QtWidgets.QTableView()
        self.view.setModel(self.proxy)
        self.view.setSortingEnabled(True)
        self.view.setAlternatingRowColors(True)
        self.view.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectionBehavior.SelectRows)
        self.view.setEditTriggers(QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers)
        self.view.verticalHeader().setVisible(False)
        self.view.horizontalHeader().setStretchLastSection(True)
        self.view.setFont(HackerFont.mono(10))
        self.view.setStyleSheet(
            "QTableView { background:#050a06; alternate-background-color:#07100a;"
            " color:#00ff66; gridline-color:#0b2a12; selection-background-color:#0b2a12;"
            " selection-color:#00ff66; border:1px solid #0b2a12; }"
            "QHeaderView::section { background:#07100a; color:#00aa44; border:1px solid #0b2a12; padding:4px; }"
        )
        self.view.sortByColumn(self.C_LAST, Qt.SortOrder.DescendingOrder)
        for col, width in ((self.C_FIRST, 130), (self.C_LAST, 130), (self.C_HITS, 54),
                           (self.C_PROTO, 52), (self.C_IP, 130), (self.C_HOST, 180),
                           (self.C_PORT, 104), (self.C_LOCATION, 150),
                           (self.C_COUNTRY, 64), (self.C_ASN, 150)):
            self.view.setColumnWidth(col, width)

        self.filter_edit.textChanged.connect(self.proxy.setFilterFixedString)
        self.filter_edit.textChanged.connect(lambda _t: self._refresh_timeline(keep_view=True)
                                             if self.timeline_mode() else None)
        self.view_combo.currentTextChanged.connect(lambda _t: self.refresh())
        self.window_combo.currentTextChanged.connect(lambda _t: self.refresh())
        self.lanes_combo.currentTextChanged.connect(lambda _t: self.refresh())
        self.refresh_btn.clicked.connect(self.refresh)
        self.limit_combo.currentTextChanged.connect(lambda _t: self.refresh())
        self.export_btn.clicked.connect(self.csvExportRequested.emit)
        self.snapshot_btn.clicked.connect(self.snapshotRequested.emit)
        self.forget_btn.clicked.connect(self._confirm_forget)

        top = QtWidgets.QHBoxLayout()
        top.addWidget(self.title)
        top.addStretch(1)
        top.addWidget(self.view_combo)
        top.addWidget(self.identity_mode)
        top.addWidget(self.limit_combo)
        top.addWidget(self.window_combo)
        top.addWidget(self.lanes_combo)
        top.addSpacing(8)
        top.addWidget(self.refresh_btn)
        top.addWidget(self.export_btn)
        top.addWidget(self.forget_btn)
        top.addWidget(self.snapshot_btn)

        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(12, 12, 12, 12)
        layout.addLayout(top)
        layout.addWidget(self.summary)
        layout.addWidget(self.filter_edit)
        timeline_page = QtWidgets.QWidget()
        tl = QtWidgets.QVBoxLayout(timeline_page)
        tl.setContentsMargins(0, 0, 0, 0)
        tl.addWidget(self.timeline_scroll, 1)
        tl.addWidget(self.detail)
        self.pages = QtWidgets.QStackedWidget()
        self.pages.addWidget(self.view)
        self.pages.addWidget(timeline_page)
        layout.addWidget(self.pages, 1)

        self.set_store(store)

    def timeline_mode(self) -> bool:
        return self.view_combo.currentText() == "TIMELINE"

    def window_seconds(self) -> int:
        idx = self.window_combo.currentIndex()
        return WINDOWS[idx][1] if 0 <= idx < len(WINDOWS) else WINDOWS[2][1]

    def lane_mode(self) -> str:
        idx = self.lanes_combo.currentIndex()
        return self.LANE_MODES[idx][1] if 0 <= idx < len(self.LANE_MODES) else "process"

    def set_rules(self, rules: RuleSet):
        self.timeline.set_rules(rules)

    def _row_matches(self, row: dict, needle: str) -> bool:
        if not needle:
            return True
        hay = " ".join(str(row.get(k, "") or "") for k in (
            "ip", "port", "proto", "host", "location", "country", "asn", "process", "executable"))
        return needle in hay.lower()

    def _refresh_timeline(self, keep_view: bool = False):
        if not self._enabled():
            self.timeline.set_data([], time.time() - self.window_seconds(), time.time())
            return
        end = time.time()
        start = end - self.window_seconds()
        needle = self.filter_edit.text().strip().lower()
        rows = [r for r in self.store.lifecycles_between(start, end, self.TIMELINE_ROWS)
                if self._row_matches(r, needle)]
        lanes = build_lanes(rows, start, end, by=self.lane_mode())
        self.timeline.set_data(lanes, start, end, self.store.samples_between(start, end),
                               keep_view=keep_view)
        self._timeline_rows = len(rows)

    def _on_bar_clicked(self, row: dict):
        self.detail.setText(TimelineWidget.describe(row).replace("\n", "   ·   "))

    def limit(self) -> int:
        idx = self.limit_combo.currentIndex()
        return self.LIMITS[idx] if 0 <= idx < len(self.LIMITS) else self.LIMITS[0]

    def set_store(self, store: Optional["SessionStore"]):
        self.store = store
        self.refresh()

    def _enabled(self) -> bool:
        return self.store is not None and self.store.enabled

    def refresh(self):
        timeline = self.timeline_mode()
        self.pages.setCurrentIndex(1 if timeline else 0)
        for widget in (self.identity_mode, self.limit_combo):
            widget.setVisible(not timeline)
        for widget in (self.window_combo, self.lanes_combo):
            widget.setVisible(timeline)
        self._timeline_rows = 0
        if timeline:
            self._refresh_timeline()
        self.model.removeRows(0, self.model.rowCount())
        columns = self.COLS + (self.IDENTITY_COLS if self.identity_mode.isChecked() else [])
        self.model.setColumnCount(len(columns))
        self.model.setHorizontalHeaderLabels(columns)
        self.title.setText("RECORDED HISTORY — " + (
            "TIMELINE" if timeline else
            "CONNECTION LIFECYCLES" if self.identity_mode.isChecked() else "CONTACTS"))
        if self.identity_mode.isChecked():
            for offset, width in enumerate((75, 220, 170, 140, 90, 220, 170, 260)):
                self.view.setColumnWidth(len(self.COLS) + offset, width)
        if not self._enabled():
            self.summary.setText(
                "History recording is OFF — nothing is read and nothing is written. "
                "Turn on ▤ HISTORY on the BLACK ICE tab to start recording.")
            for btn in (self.export_btn, self.forget_btn):
                btn.setEnabled(False)
            return
        for btn in (self.export_btn, self.forget_btn):
            btn.setEnabled(True)
        rows = ([] if timeline else
                self.store.recent_lifecycles(self.limit()) if self.identity_mode.isChecked()
                else self.store.recent(self.limit()))
        for row in rows:
            self.model.appendRow(self._row_items(row))
        contacts, samples = self.store.counts()
        runs = self.store.sessions_summary()
        watched = ""
        if runs["sessions"]:
            since = time.strftime("%Y-%m-%d", time.localtime(runs["first"]))
            watched = (f" · watched {human_duration(runs['watched'])} across "
                       f"{runs['sessions']} session(s) since {since}")
        shown = (f"{self._timeline_rows} socket lifetimes in {len(self.timeline.lanes)} lane(s)"
                 if timeline else
                 f"{len(rows)} recorded lifecycles shown" if self.identity_mode.isChecked()
                 else f"{len(rows)} of {contacts} recorded contacts")
        self.summary.setText(
            f"{shown} · {samples} bandwidth samples"
            f"{watched} · retention {SessionStore.RETENTION_DAYS} days · {self.store.path}")

    def _row_items(self, row: dict) -> List[QtGui.QStandardItem]:
        port = int(row.get("port", 0) or 0)
        svc = port_service(port)
        first = float(row.get("first_seen", 0.0) or 0.0)
        last = float(row.get("last_seen", 0.0) or 0.0)
        hits = int(row.get("hits", 0) or 0)
        ip = str(row.get("ip", "") or "")
        items = [
            self._item(_stamp(first), first),
            self._item(_stamp(last), last),
            self._item(str(hits), hits),
            self._item(str(row.get("proto", "") or "").upper()),
            self._item(ip, ip_sort_key(ip)),
            self._item(str(row.get("host", "") or "")),
            self._item(f"{port} · {svc}" if svc else str(port), port),
            self._item(str(row.get("location", "") or "")),
            self._item(str(row.get("country", "") or "")),
            self._item(str(row.get("asn", "") or "")),
            self._item(str(row.get("process", "") or "")),
        ]
        for field in ("rx_bytes", "tx_bytes"):
            # Lifecycle rows carry no byte totals; recorded contacts do (TCP).
            n = int(row.get(field, 0) or 0)
            items.append(self._item(human_bytes(n) if n else "—", n))
        if self.identity_mode.isChecked():
            started = float(row.get("process_started", 0) or 0)
            closed = row.get("closed_at")
            items.extend([
                self._item(str(row.get("pid") or "unknown"), int(row.get("pid") or 0)),
                self._item(row.get("executable") or "unavailable"),
                self._item(_stamp(started) if started else "unknown", started),
                self._item(row.get("local_ip", "")),
                self._item(str(row.get("local_port", 0)), int(row.get("local_port", 0))),
                self._item("closed (observed)" if closed is not None else "last observed; end unknown"),
                self._item(_stamp(closed) if closed is not None else "", closed or 0),
                self._item(row.get("connection_id", "")),
            ])
        brush = QtGui.QBrush(PHOSPHOR_DIM if is_privateish(ip) else PHOSPHOR)
        for it in items:
            it.setToolTip(it.text())
            it.setForeground(brush)
        return items

    @staticmethod
    def _item(text: str, sort_value=None) -> QtGui.QStandardItem:
        it = QtGui.QStandardItem(text)
        it.setEditable(False)
        if sort_value is not None:
            it.setData(sort_value, Qt.ItemDataRole.UserRole)
        return it

    def _confirm_forget(self):
        """Deleting the user's own record of their own machine, but deleting
        it all the same — so it is asked for out loud."""
        if not self._enabled():
            return
        contacts, samples = self.store.counts()
        answer = QtWidgets.QMessageBox.question(
            self, "Forget recorded history",
            f"Permanently delete {contacts} recorded contact(s) and "
            f"{samples} bandwidth sample(s) from\n{self.store.path}?\n\n"
            "This cannot be undone.",
            QtWidgets.QMessageBox.StandardButton.Yes
            | QtWidgets.QMessageBox.StandardButton.Cancel,
            QtWidgets.QMessageBox.StandardButton.Cancel)
        if answer != QtWidgets.QMessageBox.StandardButton.Yes:
            return
        self.store.clear()
        self.forgotten.emit()
        self.refresh()

    def export_csv(self, path: str):
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow([self.model.headerData(c, Qt.Orientation.Horizontal)
                        for c in range(self.model.columnCount())])
            for r in range(self.proxy.rowCount()):
                w.writerow([csv_safe(self.proxy.index(r, c).data())
                            for c in range(self.proxy.columnCount())])
