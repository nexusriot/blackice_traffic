"""The CONTACTS tab and the watchlist editor."""
import csv
import ipaddress
import json
import os
import time
from typing import Dict, List, Optional, Tuple

from PyQt6 import QtCore, QtGui, QtWidgets
from PyQt6.QtCore import Qt

from blackice import APP_NAME
from blackice.core.detect import (NEW_DESTINATION_FLOOR, BeaconDetector, ParentageBaseline,
                                   ProcessBaseline, shell_under_service, upload_to_new_destination)
from blackice.core.findings import contact_findings
from blackice.core.rules import FIREWALL_SYNTAXES, RULE_KINDS, RuleSet, WATCHLIST_TEMPLATE, firewall_rule
from blackice.core.util import _stamp, csv_safe, human_bytes, ip_sort_key, is_privateish, port_service, rollup_counts
from blackice.ui.theme import AMBER, BG, HackerFont, PHOSPHOR, fit_to_screen, PHOSPHOR_DIM, RED, _hacker_button, state_color


class ContactSortProxy(QtCore.QSortFilterProxyModel):
    """Sorts by the UserRole key (timestamps, ports, hit counts, packed IPs)
    when present, falling back to the display text."""

    def lessThan(self, left, right):
        lv = left.data(Qt.ItemDataRole.UserRole)
        rv = right.data(Qt.ItemDataRole.UserRole)
        if lv is not None and rv is not None:
            try:
                return lv < rv
            except TypeError:
                pass
        return super().lessThan(left, right)


class WatchlistDialog(QtWidgets.QDialog):
    """Edit the watchlist without leaving the app.

    A table of rules would be tidier, but the file is documented as plain and
    hand-editable and it carries the user's own comments — a structured
    editor would quietly eat them on the first save. So this edits the text,
    and earns its keep by parsing on every keystroke: the rule count and the
    exact line number of anything malformed are visible before saving, which
    the text editor the user would otherwise reach for cannot do."""

    def __init__(self, path: str, parent=None):
        super().__init__(parent)
        self.path = path
        self.setWindowTitle(f"{APP_NAME} — watchlist rules")
        fit_to_screen(self, 760, 560)
        self.setStyleSheet("QDialog { background:#050a06; }")

        self.header = QtWidgets.QLabel(f"⚑ {path}")
        self.header.setFont(HackerFont.mono(10))
        self.header.setStyleSheet("color:#00aa44;")

        self.syntax = QtWidgets.QLabel(
            "[allow] kind value [label]   ·   kinds: "
            + ", ".join(RULE_KINDS)
            + "   ·   allow = known, never flag   ·   # starts a comment")
        self.syntax.setFont(HackerFont.mono(9))
        self.syntax.setStyleSheet("color:#00aa44;")

        self.edit = QtWidgets.QPlainTextEdit()
        self.edit.setFont(HackerFont.mono(10))
        self.edit.setLineWrapMode(QtWidgets.QPlainTextEdit.LineWrapMode.NoWrap)
        self.edit.setStyleSheet(
            "QPlainTextEdit { background:#07100a; color:#00ff66;"
            " border:1px solid #0b2a12; selection-background-color:#0b2a12; }")
        self.edit.setTabChangesFocus(True)

        self.status = QtWidgets.QLabel("")
        self.status.setFont(HackerFont.mono(9))
        self.status.setWordWrap(True)

        self.save_btn = _hacker_button("▣ SAVE")
        self.reload_btn = _hacker_button("↻ RELOAD FROM DISK")
        self.cancel_btn = _hacker_button("✕ CANCEL")

        buttons = QtWidgets.QHBoxLayout()
        buttons.addWidget(self.reload_btn)
        buttons.addStretch(1)
        buttons.addWidget(self.cancel_btn)
        buttons.addWidget(self.save_btn)

        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(12, 12, 12, 12)
        layout.addWidget(self.header)
        layout.addWidget(self.syntax)
        layout.addWidget(self.edit, 1)
        layout.addWidget(self.status)
        layout.addLayout(buttons)

        self.edit.textChanged.connect(self._validate)
        self.save_btn.clicked.connect(self._save)
        self.reload_btn.clicked.connect(self.reload)
        self.cancel_btn.clicked.connect(self.reject)

        self.saved = False
        self.error = ""
        self.reload()

    def text(self) -> str:
        return self.edit.toPlainText()

    def reload(self):
        """Re-read the file, falling back to the commented template so a
        first-time user is not handed an empty box."""
        try:
            with open(self.path, encoding="utf-8") as f:
                body = f.read()
        except FileNotFoundError:
            body = WATCHLIST_TEMPLATE
        except OSError as e:
            body = WATCHLIST_TEMPLATE
            self.status.setText(f"could not read {self.path}: {e}")
        self.edit.setPlainText(body)
        self._validate()

    def _validate(self) -> "RuleSet":
        rules = RuleSet.parse(self.text(), base_dir=os.path.dirname(os.path.abspath(self.path)))
        if rules.errors:
            self.status.setStyleSheet("color:#ff3355;")
            shown = "   ".join(rules.errors[:4])
            more = f"   (+{len(rules.errors) - 4} more)" if len(rules.errors) > 4 else ""
            self.status.setText(
                f"{rules.summary()} · {len(rules.errors)} problem(s): {shown}{more}")
        else:
            self.status.setStyleSheet("color:#00aa44;")
            self.status.setText(f"{rules.summary()} · no problems")
        self.status.setToolTip("\n".join(rules.errors + rules.notes))
        # Malformed lines are skipped, not fatal, so saving stays allowed —
        # the point is that the user can see what will be ignored.
        return rules

    def _save(self):
        body = self.text()
        if body and not body.endswith("\n"):
            body += "\n"
        try:
            os.makedirs(os.path.dirname(self.path), exist_ok=True)
            with open(self.path, "w", encoding="utf-8") as f:
                f.write(body)
        except OSError as e:
            self.error = str(e)
            self.status.setStyleSheet("color:#ff3355;")
            self.status.setText(f"could not write {self.path}: {e}")
            return
        self.saved = True
        self.accept()


class ConnectionsTab(QtWidgets.QWidget):
    """Sortable, filterable live table of remote contacts."""

    COLS = ["First Seen", "Last Seen", "Proto", "State", "IP", "Host",
            "Port/Svc", "Location", "Process", "ASN/Org", "Hits",
            "RX", "TX", "Flags"]
    (C_FIRST, C_LAST, C_PROTO, C_STATE, C_IP, C_HOST,
     C_PORT, C_LOCATION, C_PROCESS, C_ASN, C_HITS,
     C_RX, C_TX, C_FLAGS) = range(14)

    FLAG_NEW = "NEW"
    FLAG_UNCONFIRMED = "?PTR"
    KEY_ROLE = Qt.ItemDataRole.UserRole + 1

    # A host doing short-lived connections (a crawler, a torrent client, a CI
    # runner) produces a new endpoint every few seconds forever. Without a cap
    # the model, the point dict and the five-second rollup pass over all of it
    # grow for as long as the app is open. Oldest-contacted rows go first.
    MAX_ROWS = 5000
    EVICT_CHUNK = 500

    snapshotRequested = QtCore.pyqtSignal()
    csvExportRequested = QtCore.pyqtSignal()
    resolveRequested = QtCore.pyqtSignal(list)
    alertRaised = QtCore.pyqtSignal(str, str)
    watchlistAppendRequested = QtCore.pyqtSignal(str, str, str)
    whoisRequested = QtCore.pyqtSignal(str)
    rulesEditRequested = QtCore.pyqtSignal()
    #: (endpoint, what is unusual about it) — a measurement, not a verdict,
    #: so it goes to the event log rather than the watchlist banner
    anomalyNoticed = QtCore.pyqtSignal(str, str)
    #: [record() kwargs] for the FINDINGS tab — the same events as
    #: alertRaised/anomalyNoticed, structured instead of joined into text
    findingsRaised = QtCore.pyqtSignal(list)

    def __init__(self):
        super().__init__()

        self.setAutoFillBackground(True)
        pal = self.palette()
        pal.setColor(QtGui.QPalette.ColorRole.Window, BG)
        self.setPalette(pal)

        self.title = QtWidgets.QLabel("CONTACT TABLE — AGGREGATED REMOTE ENDPOINTS")
        self.title.setFont(HackerFont.mono(14, bold=True))
        self.title.setStyleSheet("color:#00ff66;")

        self.filter_edit = QtWidgets.QLineEdit()
        self.filter_edit.setPlaceholderText("filter: ip / host / port / proto / location ...")
        self.filter_edit.setFont(HackerFont.mono(10))
        self.filter_edit.setStyleSheet(
            "QLineEdit { background:#07100a; color:#00ff66; border:1px solid #0b2a12; padding:4px; }"
        )

        self.count_lbl = QtWidgets.QLabel("0 contacts")
        self.count_lbl.setFont(HackerFont.mono(10))
        self.count_lbl.setStyleSheet("color:#00aa44;")

        self.clear_btn = _hacker_button("⌫ CLEAR")
        self.export_btn = _hacker_button("⤓ EXPORT CSV")
        self.rules_btn = _hacker_button("⚑ RULES")
        self.rules_btn.setToolTip("Re-read the watchlist file from disk")
        self.edit_rules_btn = _hacker_button("✎ EDIT RULES")
        self.edit_rules_btn.setToolTip("Edit the watchlist file, with live validation")
        self.edit_rules_btn.clicked.connect(self.rulesEditRequested.emit)
        self.snapshot_btn = _hacker_button("◉ SNAPSHOT")
        self.clear_btn.clicked.connect(self._clear)
        self.export_btn.clicked.connect(self.csvExportRequested.emit)
        self.snapshot_btn.clicked.connect(self.snapshotRequested.emit)

        self.model = QtGui.QStandardItemModel(0, len(self.COLS), self)
        self.model.setHorizontalHeaderLabels(self.COLS)

        self.proxy = ContactSortProxy(self)
        self.proxy.setSourceModel(self.model)
        self.proxy.setFilterCaseSensitivity(Qt.CaseSensitivity.CaseInsensitive)
        self.proxy.setFilterKeyColumn(-1)
        self.filter_edit.textChanged.connect(self._on_filter_typed)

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
        for col, width in ((self.C_FIRST, 78), (self.C_LAST, 78), (self.C_PROTO, 52),
                           (self.C_STATE, 96), (self.C_IP, 130), (self.C_HOST, 190),
                           (self.C_PORT, 104), (self.C_LOCATION, 150),
                           (self.C_PROCESS, 110), (self.C_ASN, 150), (self.C_HITS, 48),
                           (self.C_RX, 86), (self.C_TX, 86)):
            self.view.setColumnWidth(col, width)
        self.view.setContextMenuPolicy(Qt.ContextMenuPolicy.CustomContextMenu)
        self.view.customContextMenuRequested.connect(self._show_menu)

        controls = QtWidgets.QHBoxLayout()
        controls.addWidget(self.filter_edit, 1)
        controls.addWidget(self.count_lbl)
        controls.addSpacing(8)
        controls.addWidget(self.clear_btn)
        controls.addWidget(self.export_btn)
        controls.addWidget(self.rules_btn)
        controls.addWidget(self.edit_rules_btn)
        controls.addWidget(self.snapshot_btn)

        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(12, 12, 12, 12)
        layout.addWidget(self.title)
        layout.addLayout(controls)
        layout.addWidget(self.view, 1)

        self._rows: Dict[str, int] = {}
        self._points: Dict[str, dict] = {}
        self.rules = RuleSet()
        self.baseline: Optional[set] = None
        self.process_baseline: Optional[ProcessBaseline] = None
        self.parentage_baseline: Optional[ParentageBaseline] = None
        self.beacons = BeaconDetector()
        self._fcrdns: Dict[str, bool] = {}
        self.resolve_hosts = True

    # ---- inputs ---------------------------------------------------------

    def set_rules(self, rules: RuleSet):
        """Swap the watchlist and re-flag every row already on screen, so a
        reload is retroactive instead of only affecting future contacts."""
        self.rules = rules
        for key, point in self._points.items():
            row = self._rows.get(key)
            if row is None:
                continue
            self._judge(key, point)
            self._apply_flags(row, point)

    def _judge(self, key: str, point: dict):
        """Everything the rules and detectors say about one contact, with the
        allow rules applied last so they cover every channel at once: the
        watchlist, the behavioural baseline and the beacon detector. The
        beacon detector keeps measuring underneath, so deleting the allow
        rule brings the report straight back."""
        point["allow"] = self.rules.allowed(point)
        point["watch"] = self.rules.match(point)
        anomaly = self.process_baseline.judge(point) if self.process_baseline else []
        if self.parentage_baseline is not None:
            anomaly += self.parentage_baseline.judge(point)
        anomaly += shell_under_service(point.get("lineage"))
        # Reads NEW / NEW FOR, so it goes after the baselines have spoken.
        anomaly += upload_to_new_destination(dict(point, anomaly=anomaly))
        point["anomaly"] = self.rules.filter_observations(point, anomaly)
        point["beacon"] = None if point["allow"] else self.beacons.verdict(key)

    def set_baseline(self, baseline: Optional[set]):
        """Addresses seen in earlier sessions. Anything outside it is NEW.

        Rows collected before history was switched on are re-judged here:
        otherwise turning the toggle on mid-session leaves whatever is already
        on screen permanently unflagged."""
        self.baseline = baseline
        for key, point in self._points.items():
            row = self._rows.get(key)
            if row is None:
                continue
            point["new"] = bool(baseline is not None
                                and point.get("ip") not in baseline
                                and not is_privateish(str(point.get("ip", ""))))
            self._apply_flags(row, point)

    def observe_only(self, points: List[dict]):
        """Feed the rhythm detector without touching the table.

        Used while the view is frozen. A beacon is measured from the gaps
        between sightings, so a gap that exists only because somebody held
        the view still would wreck the measurement."""
        for p in points:
            key = f"{p.get('proto', '?')}:{p.get('ip', '?')}:{int(p.get('port', 0))}"
            if p.get("lifecycle", "opened") == "opened":
                self.beacons.observe(key, float(p.get("ts", time.time())))

    def _on_filter_typed(self, text: str):
        """Typing in the box always means a plain search over every column;
        only a drill-down narrows it to one."""
        self.proxy.setFilterKeyColumn(-1)
        self.proxy.setFilterFixedString(text)
        self._update_count()

    def filter_to(self, text: str, column: int = -1, whole_word: bool = False):
        """Show only the rows matching `text`, optionally in one column.

        A drill-down from a rollup knows which column it came from, so it can
        be exact where the search box has to guess: filtering the whole table
        for the country code "DE" otherwise matches Delhi and Denver."""
        self.filter_edit.blockSignals(True)
        self.filter_edit.setText(text)
        self.filter_edit.blockSignals(False)
        self.proxy.setFilterKeyColumn(column)
        if whole_word and text:
            self.proxy.setFilterRegularExpression(
                QtCore.QRegularExpression(
                    r"\b" + QtCore.QRegularExpression.escape(text) + r"\b",
                    QtCore.QRegularExpression.PatternOption.CaseInsensitiveOption))
        else:
            self.proxy.setFilterFixedString(text)
        self._update_count()

    def set_process_baseline(self, baseline: Optional["ProcessBaseline"]):
        """Swap the learned per-process profile and re-judge what is on
        screen, so enabling history mid-session is retroactive — the same
        contract set_baseline() already keeps for the NEW flag."""
        self.process_baseline = baseline
        for key, point in self._points.items():
            row = self._rows.get(key)
            if row is None:
                continue
            self._judge(key, point)
            self._apply_flags(row, point)

    def set_parentage_baseline(self, baseline: Optional["ParentageBaseline"]):
        """Who normally starts each program; retroactive like the others."""
        self.parentage_baseline = baseline
        for key, point in self._points.items():
            row = self._rows.get(key)
            if row is None:
                continue
            self._judge(key, point)
            self._apply_flags(row, point)

    def _announce_new(self, key: str, point: dict):
        """Emit observations this contact has not reported before."""
        noticed = point.setdefault("noticed", [])
        fresh = [lbl for lbl in point.get("anomaly") or [] if lbl not in noticed]
        noticed.extend(fresh)
        if fresh:
            self.anomalyNoticed.emit(f"{point.get('ip')}:{point.get('port')}", ", ".join(fresh))
            self._raise_findings(point, fresh)

    def _raise_findings(self, point: dict, labels: List[str], kind: Optional[str] = None):
        if labels:
            self.findingsRaised.emit(contact_findings(point, labels, kind))

    def _raise_watch(self, point: dict):
        self.alertRaised.emit(f"{point.get('ip')}:{point.get('port')}", ", ".join(point["watch"]))
        self._raise_findings(point, point["watch"], "watchlist")

    def set_fcrdns(self, ip: str, confirmed: bool):
        """Record whether an address's PTR name resolves back to it."""
        self._fcrdns[ip] = bool(confirmed)
        for key, point in self._points.items():
            if point.get("ip") != ip:
                continue
            point["fcrdns"] = bool(confirmed)
            row = self._rows.get(key)
            if row is not None:
                self._apply_flags(row, point)

    @staticmethod
    def _host_text(point: dict) -> str:
        """The name the program looked up when known, else the PTR name."""
        return str(point.get("domain") or point.get("host") or "")

    def _show_host(self, row: int, point: dict):
        cell = self.model.item(row, self.C_HOST)
        if cell is None:
            return
        cell.setText(self._host_text(point))
        bits = []
        if point.get("domain"):
            bits.append(f"looked up as: {point['domain']}")
        if point.get("host"):
            bits.append(f"PTR: {point['host']}")
        cell.setToolTip("\n".join(bits))

    def set_domain(self, ip: str, name: str):
        """A name a program resolved to this address (systemd-resolved)."""
        for key, point in self._points.items():
            if point.get("ip") != ip or point.get("domain") == name:
                continue
            point["domain"] = name
            row = self._rows.get(key)
            if row is None:
                continue
            self._show_host(row, point)
            before = point.get("watch") or []
            self._judge(key, point)
            self._apply_flags(row, point)
            if point["watch"] and not before:
                self._raise_watch(point)

    def set_host(self, ip: str, host: str):
        """Fill the Host column for every row sharing this address."""
        for key, point in self._points.items():
            if point.get("ip") != ip:
                continue
            point["host"] = host
            row = self._rows.get(key)
            if row is not None and self.model.item(row, self.C_HOST) is not None:
                self._show_host(row, point)
                before = point.get("watch") or []
                self._judge(key, point)
                self._apply_flags(row, point)
                if point["watch"] and not before:
                    self._raise_watch(point)

    # ---- table ----------------------------------------------------------

    def _clear(self):
        self.model.removeRows(0, self.model.rowCount())
        self._rows.clear()
        self._points.clear()
        self._update_count()

    def _update_count(self):
        total = self.model.rowCount()
        shown = self.proxy.rowCount()
        self.count_lbl.setText(
            f"{total} contacts" if shown == total else f"{shown} of {total} contacts"
        )

    def _make_item(self, text: str, sort_value=None) -> QtGui.QStandardItem:
        it = QtGui.QStandardItem(text)
        it.setEditable(False)
        if sort_value is not None:
            it.setData(sort_value, Qt.ItemDataRole.UserRole)
        return it

    @staticmethod
    def _bytes_cell(value) -> Tuple[str, int]:
        """A byte count that sorts numerically and reads as a size.

        Zero shows as an em dash: a column of "0.0 B" is a column of noise,
        and a contact with no byte figure is usually one `ss` cannot see
        (a UDP endpoint, or another user's socket) rather than a silent one."""
        n = int(value or 0)
        return (human_bytes(n) if n else "—"), n

    def set_peer_io(self, totals: Dict[str, Tuple[int, int]]):
        """Fill the RX/TX columns from the kernel's per-socket counters."""
        for key, (rx, tx) in (totals or {}).items():
            point = self._points.get(key)
            row = self._rows.get(key)
            if point is None or row is None:
                continue
            point["rx_bytes"], point["tx_bytes"] = int(rx), int(tx)
            for col, value in ((self.C_RX, rx), (self.C_TX, tx)):
                cell = self.model.item(row, col)
                if cell is None:
                    continue
                text, sort_value = self._bytes_cell(value)
                cell.setText(text)
                cell.setData(sort_value, Qt.ItemDataRole.UserRole)
            if tx >= NEW_DESTINATION_FLOOR:
                # A large upload is judged as it grows, not only when the
                # contact is next re-seen by a scan.
                self._judge(key, point)
                self._apply_flags(row, point)
                self._announce_new(key, point)

    def _flags_text(self, point: dict) -> str:
        parts = []
        if point.get("new"):
            parts.append(self.FLAG_NEW)
        parts.extend(f"⚑{lbl}" for lbl in point.get("watch") or [])
        parts.extend(f"✓{lbl}" for lbl in point.get("allow") or [])
        parts.extend(f"⚠{lbl}" for lbl in point.get("anomaly") or [])
        parts.extend(f"✗{lbl}" for lbl in point.get("exe_flags") or [])
        beacon = point.get("beacon")
        if beacon:
            parts.append(f"◷{BeaconDetector.describe(beacon)}")
        if point.get("host") and point.get("fcrdns") is False:
            parts.append(self.FLAG_UNCONFIRMED)
        return " ".join(parts)

    def _row_colour(self, point: dict) -> QtGui.QBrush:
        if point.get("watch"):
            return QtGui.QBrush(RED)
        if point.get("anomaly") or point.get("beacon") or point.get("exe_flags"):
            return QtGui.QBrush(AMBER)
        location = str(point.get("location", ""))
        if location.startswith("LOCAL"):
            return QtGui.QBrush(PHOSPHOR_DIM)
        if "unavailable" in location.lower():
            return QtGui.QBrush(AMBER)
        return QtGui.QBrush(PHOSPHOR)

    def _apply_flags(self, row: int, point: dict):
        item = self.model.item(row, self.C_FLAGS)
        if item is None:
            return
        item.setText(self._flags_text(point))
        brush = self._row_colour(point)
        for col in range(self.model.columnCount()):
            cell = self.model.item(row, col)
            if cell is not None:
                cell.setForeground(brush)
        state_cell = self.model.item(row, self.C_STATE)
        process_cell = self.model.item(row, self.C_PROCESS)
        if process_cell is not None:
            process_cell.setToolTip(
                f"Latest observed owner: PID {point.get('pid') or 'unknown'}\n"
                f"Executable: {point.get('executable') or 'unavailable'}\n"
                f"Process started: {_stamp(point['process_started']) if point.get('process_started') else 'unknown'}\n"
                + (f"Binary integrity: {', '.join(point['exe_flags'])}\n"
                   if point.get("exe_flags") else "")
                + (f"Started by: {point['lineage'].replace('>', ' → ')}\n"
                   if point.get("lineage") else "")
                + "Enable HISTORY and select CONNECTION LIFECYCLES to inspect separate owners.")
        if state_cell is not None and not point.get("watch"):
            state_cell.setForeground(QtGui.QBrush(state_color(point.get("state", ""))))

    def add_points(self, points: List[dict]):
        unresolved: List[str] = []
        sightings: List[dict] = []  # one findingsRaised per scan, not per contact
        for p in points:
            proto = p.get("proto", "?")
            ip = p.get("ip", "?")
            port = int(p.get("port", 0))
            label = p.get("label", "")
            location = p.get("location") or (
                label.split("—", 1)[1].strip() if "—" in label else label)
            ts = float(p.get("ts", time.time()))
            ts_str = time.strftime("%H:%M:%S", time.localtime(ts))
            key = f"{proto}:{ip}:{port}"
            process = p.get("process", "")
            asn = p.get("asn", "")
            state = str(p.get("state", "") or "")
            host = p.get("host", "") or ""
            svc = port_service(port)
            port_svc = f"{port} · {svc}" if svc else str(port)

            point = dict(p)
            point["location"] = location
            point["host"] = host
            if ip in self._fcrdns:
                point["fcrdns"] = self._fcrdns[ip]
            if self.resolve_hosts and not host:
                unresolved.append(ip)
            # Count new socket lifetimes, never periodic refreshes of an open socket.
            if p.get("lifecycle", "opened") == "opened":
                self.beacons.observe(key, ts)

            existing = self._points.get(key)
            noticed = list(existing.get("noticed", [])) if existing else []
            if existing is not None:
                point["new"] = existing.get("new", False)
                point["host"] = point["host"] or existing.get("host", "")
                if point.get("fcrdns") is None:
                    point["fcrdns"] = existing.get("fcrdns")
                for field in ("rx_bytes", "tx_bytes"):
                    point[field] = existing.get(field, 0)
                for field in ("parent", "lineage", "domain"):
                    point[field] = point.get(field) or existing.get(field, "")
            else:
                point["new"] = bool(self.baseline is not None
                                    and ip not in self.baseline
                                    and not is_privateish(ip))
            self._judge(key, point)

            # Say each thing once: a persistent contact is re-seen every
            # twenty seconds and must not re-announce itself every time.
            fresh, found = [], []
            proc = process or (existing or {}).get("process", "") or "?"
            # (log text, finding label): exe flags read "EXE IN /tmp (curl)"
            # in the log, but the finding keeps the program in its own column.
            observations = [(lbl, lbl) for lbl in point["anomaly"]]
            observations += [(f"{lbl} ({proc})", lbl) for lbl in point.get("exe_flags") or []]
            if point["beacon"]:
                text = BeaconDetector.describe(point["beacon"])
                observations.append((text, text))
            for text, label in observations:
                if text not in noticed:
                    noticed.append(text)
                    fresh.append(text)
                    found.append(label)
            point["noticed"] = noticed
            self._points[key] = point
            if fresh:
                self.anomalyNoticed.emit(f"{ip}:{port}", ", ".join(fresh))
            # The log says each thing once; the FINDINGS tab hears every
            # sighting, so its count and last-seen keep moving while the
            # contact keeps doing it.
            sightings += contact_findings(point, point["watch"], "watchlist")
            sightings += contact_findings(point, [label for _text, label in observations])

            if key in self._rows:
                src_row = self._rows[key]
                self.model.item(src_row, self.C_LAST).setText(ts_str)
                self.model.item(src_row, self.C_LAST).setData(ts, Qt.ItemDataRole.UserRole)
                hits_item = self.model.item(src_row, self.C_HITS)
                try:
                    hits = int(hits_item.text()) + 1
                except ValueError:
                    hits = 2
                hits_item.setText(str(hits))
                hits_item.setData(hits, Qt.ItemDataRole.UserRole)
                self.model.item(src_row, self.C_LOCATION).setText(location)
                if state:
                    self.model.item(src_row, self.C_STATE).setText(state)
                if point["host"] or point.get("domain"):
                    self._show_host(src_row, point)
                if process:
                    self.model.item(src_row, self.C_PROCESS).setText(process)
                if asn:
                    self.model.item(src_row, self.C_ASN).setText(asn)
                self._apply_flags(src_row, point)
                continue

            row = [
                self._make_item(ts_str, ts),
                self._make_item(ts_str, ts),
                self._make_item(proto.upper()),
                self._make_item(state),
                self._make_item(ip, ip_sort_key(ip)),
                self._make_item(self._host_text(point)),
                self._make_item(port_svc, port),
                self._make_item(location),
                self._make_item(process),
                self._make_item(asn),
                self._make_item("1", 1),
                self._make_item(*self._bytes_cell(point.get("rx_bytes", 0))),
                self._make_item(*self._bytes_cell(point.get("tx_bytes", 0))),
                self._make_item(self._flags_text(point)),
            ]
            row[self.C_FIRST].setData(key, self.KEY_ROLE)
            self.model.appendRow(row)
            self._rows[key] = self.model.rowCount() - 1
            self._apply_flags(self.model.rowCount() - 1, point)
            self._show_host(self.model.rowCount() - 1, point)

            if point["watch"]:
                self.alertRaised.emit(f"{ip}:{port}", ", ".join(point["watch"]))

        if sightings:
            self.findingsRaised.emit(sightings)
        if unresolved:
            self.resolveRequested.emit(sorted(set(unresolved)))
        self._enforce_cap()
        self._update_count()

    def _enforce_cap(self):
        """Drop the least recently contacted rows once the table is over
        MAX_ROWS, in chunks so this does not run on every single scan."""
        overflow = self.model.rowCount() - self.MAX_ROWS
        if overflow < self.EVICT_CHUNK:
            return
        last_seen: Dict[str, float] = {}
        for key, row in self._rows.items():
            item = self.model.item(row, self.C_LAST)
            value = item.data(Qt.ItemDataRole.UserRole) if item is not None else None
            last_seen[key] = float(value or 0.0)
        doomed = sorted(last_seen, key=lambda k: last_seen[k])[:overflow]
        # Descending row order: removing a row shifts every row after it.
        for row in sorted((self._rows[k] for k in doomed if k in self._rows),
                          reverse=True):
            self.model.removeRow(row)
        for key in doomed:
            self._points.pop(key, None)
        # Row numbers below a removed row moved, so the index is rebuilt from
        # the model rather than patched.
        self._rows = {}
        for row in range(self.model.rowCount()):
            item = self.model.item(row, self.C_FIRST)
            if item is not None:
                self._rows[str(item.data(self.KEY_ROLE))] = row

    # ---- rollups and export ---------------------------------------------

    def points(self) -> List[dict]:
        return list(self._points.values())

    def rollup(self, field: str, limit: int = 8) -> List[Tuple[str, int]]:
        return rollup_counts(self.points(), field, limit)

    def export_csv(self, path: str):
        """Export what the table shows: the active filter and the current sort
        order, so the file matches the view the user exported from."""
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(self.COLS)
            for r in range(self.proxy.rowCount()):
                w.writerow([
                    csv_safe(self.proxy.index(r, c).data())
                    for c in range(self.proxy.columnCount())
                ])

    def visible_points(self) -> List[dict]:
        """The rows the filter and sort currently show, in view order."""
        out = []
        for r in range(self.proxy.rowCount()):
            key = self.proxy.index(r, self.C_FIRST).data(self.KEY_ROLE)
            point = self._points.get(key)
            if point is not None:
                out.append(point)
        return out

    def export_json(self, path: str):
        """The same visible rows as the CSV export, but with the raw values —
        coordinates and country code included — instead of display strings."""
        with open(path, "w", encoding="utf-8") as f:
            json.dump(self.visible_points(), f, indent=2, sort_keys=True)

    # ---- context menu ---------------------------------------------------

    def row_at(self, pos: QtCore.QPoint) -> Optional[dict]:
        index = self.view.indexAt(pos)
        if not index.isValid():
            return None
        key = self.proxy.index(index.row(), self.C_FIRST).data(self.KEY_ROLE)
        return self._points.get(key)

    def _show_menu(self, pos: QtCore.QPoint):
        point = self.row_at(pos)
        if point is None:
            return
        menu = self.build_menu(point)
        menu.exec(self.view.viewport().mapToGlobal(pos))

    def build_menu(self, point: dict) -> QtWidgets.QMenu:
        ip = str(point.get("ip", ""))
        asn = str(point.get("asn", ""))
        country = str(point.get("country", ""))
        clip = QtWidgets.QApplication.clipboard()

        menu = QtWidgets.QMenu(self)
        menu.setFont(HackerFont.mono(10))
        menu.addAction(f"Copy {ip}", lambda: clip and clip.setText(ip))
        menu.addAction("Copy row as CSV",
                       lambda: clip and clip.setText(self._row_csv(point)))
        menu.addSeparator()
        menu.addAction(f"Filter to {ip}", lambda: self.filter_edit.setText(ip))
        if asn:
            menu.addAction(f"Filter to {asn}", lambda: self.filter_edit.setText(asn))
        if country:
            menu.addAction(f"Filter to {country}",
                           lambda: self.filter_edit.setText(country))
        menu.addSeparator()
        menu.addAction(
            f"Add {ip} to watchlist",
            lambda: self.watchlistAppendRequested.emit("cidr", self._host_cidr(ip), ""))
        if asn:
            menu.addAction(
                f"Add {asn.split(' ')[0]} to watchlist",
                lambda: self.watchlistAppendRequested.emit("asn", asn.split(" ")[0], ""))
        allow = menu.addMenu("Allow — stop flagging")
        allow.setFont(HackerFont.mono(10))
        allow.setToolTip("Appends an allow rule to the watchlist. Watchlist hits, "
                         "behavioural observations and beacon reports for matching "
                         "contacts are suppressed; binary integrity flags are not.")
        allow.addAction(
            f"this address ({ip})",
            lambda: self.watchlistAppendRequested.emit("allow cidr", self._host_cidr(ip), ""))
        if asn:
            allow.addAction(
                f"this network ({asn.split(' ')[0]})",
                lambda: self.watchlistAppendRequested.emit("allow asn", asn.split(" ")[0], ""))
        process = str(point.get("process", "") or "")
        if process and " " not in process:
            allow.addAction(
                f"this program ({process})",
                lambda: self.watchlistAppendRequested.emit("allow process", process, ""))
        menu.addSeparator()
        rules = menu.addMenu("Copy firewall rule")
        rules.setFont(HackerFont.mono(10))
        rules.setToolTip("Puts the rule on the clipboard. Nothing is applied.")
        port = int(point.get("port", 0) or 0)
        proto = str(point.get("proto", "tcp"))
        for syntax in FIREWALL_SYNTAXES:
            text = firewall_rule(syntax, ip, port, proto)
            if not text:
                continue
            rules.addAction(f"{syntax}: {text}",
                            lambda t=text: clip and clip.setText(t))
        menu.addSeparator()
        menu.addAction("Look up WHOIS in browser (external)",
                       lambda: self.whoisRequested.emit(ip))
        return menu

    @staticmethod
    def _host_cidr(ip: str) -> str:
        """A single address as a network, so it can be written as a cidr rule."""
        try:
            addr = ipaddress.ip_address(ip)
        except ValueError:
            return ip
        return f"{ip}/{32 if addr.version == 4 else 128}"

    def _row_csv(self, point: dict) -> str:
        key = f"{point.get('proto')}:{point.get('ip')}:{point.get('port')}"
        row = self._rows.get(key)
        if row is None:
            return ""
        return ",".join(csv_safe(self.model.index(row, c).data())
                        for c in range(self.model.columnCount()))
