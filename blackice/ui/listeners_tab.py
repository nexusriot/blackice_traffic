"""The LISTEN tab."""
import csv
from typing import Dict, List, Optional

from PyQt6 import QtCore, QtGui, QtWidgets
from PyQt6.QtCore import Qt

from blackice.core.listeners import EXPOSURE_LAN, EXPOSURE_UNKNOWN, EXPOSURE_WORLD, describe_listener, listener_diff, listener_key
from blackice.util.fmt import csv_safe
from blackice.util.net import ip_sort_key, port_service
from blackice.ui.contacts_tab import ContactSortProxy
from blackice.ui.theme import AMBER, BG, HackerFont, PHOSPHOR, PHOSPHOR_DIM, RED, _hacker_button


class ListenersTab(QtWidgets.QWidget):
    """What this host is accepting on — the sockets the scanner used to skip.

    A remote contact says who the machine reached out to; this says who can
    reach in, which for anything calling itself a defender is the more
    important half."""

    COLS = ["Proto", "Bind", "Port/Svc", "Exposure", "Process", "PID", "Note"]
    C_PROTO, C_BIND, C_PORT, C_EXPOSURE, C_PROCESS, C_PID, C_NOTE = range(7)

    snapshotRequested = QtCore.pyqtSignal()
    csvExportRequested = QtCore.pyqtSignal()
    #: sockets that appeared / disappeared since the previous scan
    listenersOpened = QtCore.pyqtSignal(list)
    listenersClosed = QtCore.pyqtSignal(list)

    def __init__(self):
        super().__init__()
        self.setAutoFillBackground(True)
        pal = self.palette()
        pal.setColor(QtGui.QPalette.ColorRole.Window, BG)
        self.setPalette(pal)

        self.title = QtWidgets.QLabel("ATTACK SURFACE — LISTENING SOCKETS")
        self.title.setFont(HackerFont.mono(14, bold=True))
        self.title.setStyleSheet("color:#00ff66;")

        self.summary = QtWidgets.QLabel("—")
        self.summary.setFont(HackerFont.mono(10))
        self.summary.setStyleSheet("color:#00aa44;")

        self.world_only = QtWidgets.QCheckBox("WORLD-REACHABLE ONLY")
        self.world_only.setFont(HackerFont.mono(10))
        self.world_only.setStyleSheet("QCheckBox { color:#ffcc33; }")

        self.export_btn = _hacker_button("⤓ EXPORT CSV")
        self.export_btn.clicked.connect(self.csvExportRequested.emit)

        self.snapshot_btn = _hacker_button("◉ SNAPSHOT")
        self.snapshot_btn.clicked.connect(self.snapshotRequested.emit)

        self.model = QtGui.QStandardItemModel(0, len(self.COLS), self)
        self.model.setHorizontalHeaderLabels(self.COLS)
        self.proxy = ContactSortProxy(self)
        self.proxy.setSourceModel(self.model)
        self.proxy.setFilterCaseSensitivity(Qt.CaseSensitivity.CaseInsensitive)
        self.proxy.setFilterKeyColumn(self.C_EXPOSURE)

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
        self.view.sortByColumn(self.C_PORT, Qt.SortOrder.AscendingOrder)
        for col, width in ((self.C_PROTO, 60), (self.C_BIND, 150), (self.C_PORT, 110),
                           (self.C_EXPOSURE, 90), (self.C_PROCESS, 130), (self.C_PID, 64)):
            self.view.setColumnWidth(col, width)

        self.world_only.toggled.connect(self._on_world_only)

        top = QtWidgets.QHBoxLayout()
        top.addWidget(self.title)
        top.addStretch(1)
        top.addWidget(self.world_only)
        top.addSpacing(12)
        top.addWidget(self.export_btn)
        top.addWidget(self.snapshot_btn)

        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(12, 12, 12, 12)
        layout.addLayout(top)
        layout.addWidget(self.summary)
        layout.addWidget(self.view, 1)

        self._keys: List[str] = []
        # None until the first scan lands: the sockets already open when the
        # app started are the baseline, not ninety-eight ports "opening".
        self._prev: Optional[Dict[str, dict]] = None

    def _on_world_only(self, on: bool):
        self.proxy.setFilterFixedString(EXPOSURE_WORLD if on else "")

    def set_listeners(self, listeners: List[dict]):
        """Listening sockets are a state, not a stream: rebuild whenever the
        set changes so a service that stopped disappears from the table."""
        current = {listener_key(l): l for l in listeners}
        keys = sorted(current)
        self._emit_diff(current)
        world = sum(1 for l in listeners if l.get("exposure") == EXPOSURE_WORLD)
        flagged = [l for l in listeners if l.get("note")]
        self.summary.setText(
            f"{len(listeners)} listening · {world} reachable from any interface"
            + (f" · {len(flagged)} sensitive" if flagged else "")
        )
        if keys == self._keys:
            return
        self._keys = keys

        header = self.view.horizontalHeader()
        sort_col, sort_order = header.sortIndicatorSection(), header.sortIndicatorOrder()
        self.model.removeRows(0, self.model.rowCount())
        for l in sorted(listeners, key=lambda x: (int(x.get("port", 0)), str(x.get("ip", "")))):
            port = int(l.get("port", 0))
            svc = port_service(port)
            exposure = str(l.get("exposure", EXPOSURE_UNKNOWN))
            note = str(l.get("note", ""))
            items = [
                self._item(str(l.get("proto", "")).upper()),
                self._item(str(l.get("ip", "")), ip_sort_key(str(l.get("ip", "")))),
                self._item(f"{port} · {svc}" if svc else str(port), port),
                self._item(exposure),
                self._item(str(l.get("process", "")) or "—"),
                self._item(str(l.get("pid", 0) or ""), int(l.get("pid", 0) or 0)),
                self._item(note),
            ]
            colour = PHOSPHOR_DIM
            if exposure == EXPOSURE_WORLD:
                colour = RED if note else AMBER
            elif exposure == EXPOSURE_LAN:
                colour = PHOSPHOR
            brush = QtGui.QBrush(colour)
            for it in items:
                it.setForeground(brush)
            self.model.appendRow(items)
        self.view.sortByColumn(sort_col, sort_order)

    def _emit_diff(self, current: Dict[str, dict]):
        """Report what changed since the last scan.

        A listening-socket inventory is a photograph; the difference between
        two of them is the thing worth waking somebody for. The set was
        already being computed to decide whether to rebuild the table — it
        was just thrown away."""
        previous, self._prev = self._prev, dict(current)
        opened, closed = listener_diff(previous, current)
        if opened:
            self.listenersOpened.emit(opened)
        if closed:
            self.listenersClosed.emit(closed)

    describe = staticmethod(lambda listener: describe_listener(listener))

    @staticmethod
    def _item(text: str, sort_value=None) -> QtGui.QStandardItem:
        it = QtGui.QStandardItem(text)
        it.setEditable(False)
        if sort_value is not None:
            it.setData(sort_value, Qt.ItemDataRole.UserRole)
        return it

    def export_csv(self, path: str):
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(self.COLS)
            for r in range(self.proxy.rowCount()):
                w.writerow([csv_safe(self.proxy.index(r, c).data())
                            for c in range(self.proxy.columnCount())])
