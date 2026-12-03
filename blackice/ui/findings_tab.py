"""The FINDINGS tab: what the detectors raised, until somebody has looked."""
import csv
import ipaddress
from typing import Dict, List, Optional

from PyQt6 import QtCore, QtGui, QtWidgets
from PyQt6.QtCore import Qt

from blackice.core.findings import (ACKED, ALERT, ALLOWABLE, DAY, OPEN, SEVERITY_RANK, SNOOZED, WARN,
                                    FindingsRegistry)
from blackice.util.fmt import _stamp, csv_safe
from blackice.ui.contacts_tab import ContactSortProxy
from blackice.ui.theme import AMBER, BG, HackerFont, PHOSPHOR, PHOSPHOR_DIM, RED, _hacker_button

KEY_ROLE = Qt.ItemDataRole.UserRole + 7


class FindingsProxy(ContactSortProxy):
    """Text filter over every column, plus 'hide what was already reviewed'."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.show_reviewed = False

    def filterAcceptsRow(self, row, parent):
        if not self.show_reviewed:
            state = self.sourceModel().index(row, FindingsTab.C_STATE, parent).data(Qt.ItemDataRole.UserRole)
            if state != OPEN:
                return False
        return super().filterAcceptsRow(row, parent)


class FindingsTab(QtWidgets.QWidget):
    """One row per finding — a rule hit by an endpoint, a shell under a
    server, a program's unusual upload — deduplicated and counted, with the
    review state that the event log and the banner never had."""

    COLS = ["Sev", "Kind", "Subject", "Process", "Finding", "First Seen", "Last Seen", "Count", "State"]
    (C_SEV, C_KIND, C_SUBJECT, C_PROCESS, C_FINDING,
     C_FIRST, C_LAST, C_COUNT, C_STATE) = range(9)

    SEV_TEXT = {ALERT: "ALERT", WARN: "WARN", "info": "INFO"}

    snapshotRequested = QtCore.pyqtSignal()
    csvExportRequested = QtCore.pyqtSignal()
    #: review state changed (badge, tray and the store need to know)
    changed = QtCore.pyqtSignal()
    drillDown = QtCore.pyqtSignal(str, str)
    watchlistAppendRequested = QtCore.pyqtSignal(str, str, str)

    def __init__(self, registry: Optional[FindingsRegistry] = None):
        super().__init__()
        self.registry = registry if registry is not None else FindingsRegistry()
        self.setAutoFillBackground(True)
        pal = self.palette()
        pal.setColor(QtGui.QPalette.ColorRole.Window, BG)
        self.setPalette(pal)

        self.title = QtWidgets.QLabel("FINDINGS — WHAT DESERVES A LOOK")
        self.title.setFont(HackerFont.mono(14, bold=True))
        self.title.setStyleSheet("color:#00ff66;")

        self.summary = QtWidgets.QLabel("nothing found yet")
        self.summary.setFont(HackerFont.mono(10))
        self.summary.setStyleSheet("color:#00aa44;")

        self.filter_edit = QtWidgets.QLineEdit()
        self.filter_edit.setPlaceholderText("filter: kind / address / program / finding …")
        self.filter_edit.setFont(HackerFont.mono(10))
        self.filter_edit.setStyleSheet(
            "QLineEdit { background:#07100a; color:#00ff66; border:1px solid #0b2a12; padding:4px; }")

        self.show_reviewed = QtWidgets.QCheckBox("SHOW REVIEWED")
        self.show_reviewed.setFont(HackerFont.mono(10))
        self.show_reviewed.setStyleSheet("QCheckBox { color:#00aa44; }")
        self.show_reviewed.setToolTip("Also list acknowledged and snoozed findings")

        self.ack_btn = _hacker_button("✓ ACKNOWLEDGE")
        self.ack_btn.setToolTip("Mark the selected findings as looked at. Recurrences are "
                                "still counted but do not reopen them.")
        self.snooze_btn = _hacker_button("◷ SNOOZE 24H")
        self.snooze_btn.setToolTip("Hide for a day. If it happens again meanwhile it comes "
                                   "back open; if not, it is acknowledged.")
        self.reopen_btn = _hacker_button("↺ REOPEN")
        self.ack_all_btn = _hacker_button("✓ ACK ALL SHOWN")
        self.export_btn = _hacker_button("⤓ EXPORT CSV")
        self.snapshot_btn = _hacker_button("◉ SNAPSHOT")
        self.export_btn.clicked.connect(self.csvExportRequested.emit)
        self.snapshot_btn.clicked.connect(self.snapshotRequested.emit)
        self.ack_btn.clicked.connect(lambda: self.acknowledge(self.selected_keys()))
        self.snooze_btn.clicked.connect(lambda: self.snooze(self.selected_keys()))
        self.reopen_btn.clicked.connect(lambda: self.reopen(self.selected_keys()))
        self.ack_all_btn.clicked.connect(lambda: self.acknowledge(self.shown_keys()))

        self.model = QtGui.QStandardItemModel(0, len(self.COLS), self)
        self.model.setHorizontalHeaderLabels(self.COLS)
        self.proxy = FindingsProxy(self)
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
            "QHeaderView::section { background:#07100a; color:#00aa44; border:1px solid #0b2a12; padding:4px; }")
        for col, width in ((self.C_SEV, 60), (self.C_KIND, 90), (self.C_SUBJECT, 190),
                           (self.C_PROCESS, 130), (self.C_FINDING, 360), (self.C_FIRST, 180),
                           (self.C_LAST, 180), (self.C_COUNT, 60)):
            self.view.setColumnWidth(col, width)
        self.view.sortByColumn(self.C_SEV, Qt.SortOrder.AscendingOrder)
        self.view.setContextMenuPolicy(Qt.ContextMenuPolicy.CustomContextMenu)
        self.view.customContextMenuRequested.connect(self._show_menu)
        self.view.doubleClicked.connect(self._on_double_click)

        self.filter_edit.textChanged.connect(self._on_filter)
        self.show_reviewed.toggled.connect(self._on_show_reviewed)

        top = QtWidgets.QHBoxLayout()
        top.addWidget(self.title)
        top.addStretch(1)
        top.addWidget(self.show_reviewed)
        top.addSpacing(12)
        top.addWidget(self.export_btn)
        top.addWidget(self.snapshot_btn)

        actions = QtWidgets.QHBoxLayout()
        actions.addWidget(self.filter_edit, 1)
        for btn in (self.ack_btn, self.snooze_btn, self.reopen_btn, self.ack_all_btn):
            actions.addWidget(btn)

        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(12, 12, 12, 12)
        layout.addLayout(top)
        layout.addWidget(self.summary)
        layout.addLayout(actions)
        layout.addWidget(self.view, 1)

        self._rows: Dict[str, int] = {}
        self._sigs: Dict[str, tuple] = {}
        self._stale = False

    def refresh_if_visible(self):
        """Redraw now if on screen; otherwise only the one-line summary, and
        the table the next time the tab is shown. A busy host can raise a
        sighting per flagged contact per scan."""
        if self.isVisible():
            self.refresh()
        else:
            self._stale = True
            self._update_summary()

    def showEvent(self, e):
        if self._stale:
            self.refresh()
        super().showEvent(e)

    # ---- model -------------------------------------------------------------

    @staticmethod
    def _item(text: str, sort_value=None) -> QtGui.QStandardItem:
        it = QtGui.QStandardItem(str(text))
        it.setEditable(False)
        if sort_value is not None:
            it.setData(sort_value, Qt.ItemDataRole.UserRole)
        return it

    @staticmethod
    def _colour(row: dict) -> QtGui.QBrush:
        if row["state"] != OPEN:
            return QtGui.QBrush(PHOSPHOR_DIM)
        return QtGui.QBrush({ALERT: RED, WARN: AMBER}.get(row["severity"], PHOSPHOR))

    @staticmethod
    def _state_text(row: dict) -> str:
        if row["state"] == SNOOZED:
            return f"snoozed → {_stamp(row['snooze_until'])[11:16]}"
        return {OPEN: "OPEN", ACKED: "reviewed"}.get(row["state"], row["state"])

    @staticmethod
    def describe(row: dict) -> str:
        """Tooltip: everything known about the finding's subject."""
        d = row.get("detail") or {}
        bits = [row["label"]]
        for key, title in (("proto", "protocol"), ("location", "location"), ("asn", "network"),
                           ("domain", "looked up as"), ("host", "PTR"), ("pid", "pid"),
                           ("executable", "binary"), ("lineage", "started by")):
            if d.get(key):
                value = str(d[key]).replace(">", " → ") if key == "lineage" else d[key]
                bits.append(f"{title}: {value}")
        if d.get("examples"):
            bits.append("e.g. " + ", ".join(str(n) for n in d["examples"]))
        bits.append(f"seen {row['count']}× · first {_stamp(row['first_seen'])}"
                     f" · last {_stamp(row['last_seen'])}")
        return "\n".join(bits)

    def _cells(self, row: dict) -> List[QtGui.QStandardItem]:
        cells = [
            self._item(self.SEV_TEXT.get(row["severity"], row["severity"].upper()),
                       (row["state"] != OPEN, SEVERITY_RANK.get(row["severity"], 9), -row["last_seen"])),
            self._item(row["kind"]),
            self._item(row["subject"]),
            self._item(row["process"]),
            self._item(row["label"]),
            self._item(_stamp(row["first_seen"]), row["first_seen"]),
            self._item(_stamp(row["last_seen"]), row["last_seen"]),
            self._item(row["count"], row["count"]),
            self._item(self._state_text(row), row["state"]),
        ]
        cells[self.C_SEV].setData(row["key"], KEY_ROLE)
        cells[self.C_FINDING].setToolTip(self.describe(row))
        brush = self._colour(row)
        for cell in cells:
            cell.setForeground(brush)
        return cells

    @staticmethod
    def _signature(row: dict) -> tuple:
        return (row["state"], row["count"], row["last_seen"], row["label"], row["process"],
                row["snooze_until"], row["severity"])

    def refresh(self):
        """Bring the table in line with the registry, in place, so the
        selection and scroll position survive a scan's worth of updates.

        Only rows whose finding changed are touched, with the proxy's live
        re-sorting paused: every cell write otherwise re-sorts and re-filters
        the whole table, which made a thousand findings take minutes."""
        self._stale = False
        self.proxy.setDynamicSortFilter(False)
        try:
            seen = set()
            for row in self.registry.rows():
                key = row["key"]
                seen.add(key)
                sig = self._signature(row)
                index = self._rows.get(key)
                if index is None:
                    self.model.appendRow(self._cells(row))
                    self._rows[key] = self.model.rowCount() - 1
                elif self._sigs.get(key) != sig:
                    for col, fresh in enumerate(self._cells(row)):
                        cell = self.model.item(index, col)
                        cell.setText(fresh.text())
                        cell.setData(fresh.data(Qt.ItemDataRole.UserRole), Qt.ItemDataRole.UserRole)
                        cell.setForeground(fresh.foreground())
                        cell.setToolTip(fresh.toolTip())
                self._sigs[key] = sig
            gone = [k for k in self._rows if k not in seen]
            if gone:
                for index in sorted((self._rows[k] for k in gone), reverse=True):
                    self.model.removeRow(index)
                for key in gone:
                    self._sigs.pop(key, None)
                self._rows = {str(self.model.item(r, self.C_SEV).data(KEY_ROLE)): r
                              for r in range(self.model.rowCount())}
        finally:
            self.proxy.setDynamicSortFilter(True)
        self.proxy.invalidate()
        header = self.view.horizontalHeader()
        self.proxy.sort(header.sortIndicatorSection(), header.sortIndicatorOrder())
        self._update_summary()

    def _update_summary(self):
        c = self.registry.counts()
        if not len(self.registry):
            self.summary.setText("nothing found yet — findings appear here as the detectors raise them")
            return
        self.summary.setText(
            f"{c['open']} open ({c[ALERT]} alert, {c[WARN]} warn, {c['info']} info) · "
            f"{c['acked']} reviewed · {c['snoozed']} snoozed")

    # ---- selection and review ---------------------------------------------

    def _key_at(self, proxy_row: int) -> str:
        return str(self.proxy.index(proxy_row, self.C_SEV).data(KEY_ROLE) or "")

    def selected_keys(self) -> List[str]:
        rows = {i.row() for i in self.view.selectionModel().selectedRows()}
        return [k for k in (self._key_at(r) for r in sorted(rows)) if k]

    def shown_keys(self) -> List[str]:
        return [k for k in (self._key_at(r) for r in range(self.proxy.rowCount())) if k]

    def _apply(self, fn, keys: List[str]):
        if keys and fn(keys):
            self.refresh()
            self.changed.emit()

    def acknowledge(self, keys: List[str]):
        self._apply(self.registry.acknowledge, keys)

    def snooze(self, keys: List[str], seconds: float = DAY):
        self._apply(lambda k: self.registry.snooze(k, seconds), keys)

    def reopen(self, keys: List[str]):
        self._apply(self.registry.reopen, keys)

    def _on_filter(self, text: str):
        self.proxy.setFilterFixedString(text)

    def _on_show_reviewed(self, on: bool):
        self.proxy.show_reviewed = bool(on)
        self.proxy.invalidate()

    # ---- menu --------------------------------------------------------------

    def _show_menu(self, pos: QtCore.QPoint):
        index = self.view.indexAt(pos)
        if not index.isValid():
            return
        keys = self.selected_keys() or [self._key_at(index.row())]
        row = self.registry.get(self._key_at(index.row()))
        if row is not None:
            self.build_menu(row, keys).exec(self.view.viewport().mapToGlobal(pos))

    def build_menu(self, row: dict, keys: Optional[List[str]] = None) -> QtWidgets.QMenu:
        keys = keys or [row["key"]]
        menu = QtWidgets.QMenu(self)
        menu.setFont(HackerFont.mono(10))
        n = f" ({len(keys)})" if len(keys) > 1 else ""
        menu.addAction(f"Acknowledge{n}", lambda: self.acknowledge(keys))
        menu.addAction(f"Snooze 24h{n}", lambda: self.snooze(keys))
        menu.addAction(f"Reopen{n}", lambda: self.reopen(keys))
        menu.addSeparator()
        ip = str((row.get("detail") or {}).get("ip", "") or "")
        if ip:
            menu.addAction(f"Show {ip} in CONTACTS", lambda: self.drillDown.emit("ip", ip))
        if row.get("process"):
            menu.addAction(f"Show {row['process']} in CONTACTS",
                           lambda: self.drillDown.emit("process", row["process"]))
        clip = QtWidgets.QApplication.clipboard()
        menu.addAction("Copy finding", lambda: clip and clip.setText(
            f"{row['subject']} — {row['label']} [{row['kind']}]"))
        if row["kind"] in ALLOWABLE:
            # (text, rule kind, value) — the menu appears only when there is
            # something an allow rule could name (an NXDOMAIN burst has none)
            choices = []
            if ip:
                choices.append((f"this address ({ip})", "allow cidr", self._host_cidr(ip)))
            if row["kind"] == "dns" and row["subject"] != "resolver":
                choices.append((f"this domain ({row['subject']})", "allow host", row["subject"]))
            process = str(row.get("process") or "")
            if process and " " not in process:
                choices.append((f"this program ({process})", "allow process", process))
            if choices:
                menu.addSeparator()
                allow = menu.addMenu("Allow — stop flagging")
                allow.setFont(HackerFont.mono(10))
                allow.setToolTip("Appends an allow rule to the watchlist and acknowledges this finding.")
                for text, kind, value in choices:
                    allow.addAction(text, lambda _=False, k=kind, v=value:
                                    self._allow(k, v, row["key"]))
        return menu

    @staticmethod
    def _host_cidr(ip: str) -> str:
        try:
            return f"{ip}/{32 if ipaddress.ip_address(ip).version == 4 else 128}"
        except ValueError:
            return ip

    def _allow(self, kind: str, value: str, key: str):
        self.watchlistAppendRequested.emit(kind, value, "")
        self.acknowledge([key])

    def _on_double_click(self, index: QtCore.QModelIndex):
        row = self.registry.get(self._key_at(index.row()))
        ip = str(((row or {}).get("detail") or {}).get("ip", "") or "")
        if ip:
            self.drillDown.emit("ip", ip)

    # ---- export ------------------------------------------------------------

    def export_csv(self, path: str):
        """Every finding, reviewed or not, with its full description."""
        fields = ["severity", "kind", "subject", "process", "label", "first_seen", "last_seen",
                  "count", "state"]
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(fields + ["detail"])
            for row in self.registry.rows():
                values = [row[k] for k in fields]
                values[5], values[6] = _stamp(values[5]), _stamp(values[6])
                w.writerow([csv_safe(v) for v in values]
                           + [csv_safe(self.describe(row).replace("\n", " | "))])
