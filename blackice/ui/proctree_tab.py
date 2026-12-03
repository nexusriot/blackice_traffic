"""The PROCS tab: socket owners under the processes that launched them."""
import time
from typing import Dict, List, Optional, Set

from PyQt6 import QtCore, QtGui, QtWidgets
from PyQt6.QtCore import Qt

from blackice.core.detect import shell_under_service
from blackice.core.sensors.proctree import UNATTRIBUTED_PID, build_process_tree
from blackice.core.rules import RuleSet
from blackice.util.fmt import _stamp
from blackice.util.net import port_service
from blackice.ui.theme import AMBER, BG, PHOSPHOR, PHOSPHOR_DIM, RED, HackerFont, _hacker_button


class ProcessTreeTab(QtWidgets.QWidget):
    """Who started the program that is talking.

    Rebuilt from the latest scan only while the tab is on screen (a tree of
    a few hundred items is cheap, but not free every second for nobody), and
    the user's expanded/collapsed choices survive the rebuild."""

    COLS = ["Process / socket", "PID", "User", "Sockets", "Detail", "Flags"]
    C_NAME, C_PID, C_USER, C_COUNT, C_DETAIL, C_FLAGS = range(6)

    #: item data: ("proc", pid) or ("sock", key)
    KEY_ROLE = Qt.ItemDataRole.UserRole + 1

    snapshotRequested = QtCore.pyqtSignal()
    #: a process was double-clicked: filter CONTACTS to it
    drillDown = QtCore.pyqtSignal(str, str)

    def __init__(self):
        super().__init__()
        self.setAutoFillBackground(True)
        pal = self.palette()
        pal.setColor(QtGui.QPalette.ColorRole.Window, BG)
        self.setPalette(pal)

        self.rules = RuleSet()
        self._processes: Dict[int, dict] = {}
        self._sockets: List[dict] = []
        self._listeners: List[dict] = []
        self._collapsed: Set[str] = set()
        self._dirty = False
        self._frozen = False
        self.updated_at = 0.0

        self.title = QtWidgets.QLabel("PROCESS TREE — WHO STARTED WHAT IS TALKING")
        self.title.setFont(HackerFont.mono(14, bold=True))
        self.title.setStyleSheet("color:#00ff66;")

        self.summary = QtWidgets.QLabel("waiting for the first scan…")
        self.summary.setFont(HackerFont.mono(10))
        self.summary.setStyleSheet("color:#00aa44;")

        self.filter = QtWidgets.QLineEdit()
        self.filter.setPlaceholderText("filter: name, pid, user, path, address…")
        self.filter.setFont(HackerFont.mono(10))
        self.filter.setStyleSheet(
            "QLineEdit { background:#07100a; color:#00ff66; border:1px solid #0b2a12; padding:3px; }")
        self.filter.textChanged.connect(lambda _t: self.rebuild())

        self.flagged_only = QtWidgets.QCheckBox("FLAGGED ONLY")
        self.flagged_only.setFont(HackerFont.mono(10))
        self.flagged_only.setStyleSheet("QCheckBox { color:#ffcc33; }")
        self.flagged_only.toggled.connect(lambda _on: self.rebuild())

        self.expand_btn = _hacker_button("⊞ EXPAND")
        self.expand_btn.clicked.connect(self._expand_all)
        self.collapse_btn = _hacker_button("⊟ COLLAPSE")
        self.collapse_btn.clicked.connect(self._collapse_all)
        self.snapshot_btn = _hacker_button("◉ SNAPSHOT")
        self.snapshot_btn.clicked.connect(self.snapshotRequested.emit)

        self.tree = QtWidgets.QTreeWidget()
        self.tree.setColumnCount(len(self.COLS))
        self.tree.setHeaderLabels(self.COLS)
        self.tree.setFont(HackerFont.mono(10))
        self.tree.setAlternatingRowColors(True)
        self.tree.setUniformRowHeights(True)
        self.tree.setStyleSheet(
            "QTreeWidget { background:#050a06; alternate-background-color:#07100a;"
            " color:#00ff66; selection-background-color:#0b2a12; selection-color:#00ff66;"
            " border:1px solid #0b2a12; }"
            "QHeaderView::section { background:#07100a; color:#00aa44; border:1px solid #0b2a12; padding:4px; }")
        for col, width in ((self.C_NAME, 380), (self.C_PID, 70), (self.C_USER, 90),
                           (self.C_COUNT, 70), (self.C_DETAIL, 340)):
            self.tree.setColumnWidth(col, width)
        self.tree.itemExpanded.connect(lambda it: self._collapsed.discard(self._key(it)))
        self.tree.itemCollapsed.connect(lambda it: self._collapsed.add(self._key(it)))
        self.tree.itemDoubleClicked.connect(self._on_double_click)

        top = QtWidgets.QHBoxLayout()
        top.addWidget(self.title)
        top.addStretch(1)
        top.addWidget(self.flagged_only)
        top.addSpacing(12)
        top.addWidget(self.expand_btn)
        top.addWidget(self.collapse_btn)
        top.addWidget(self.snapshot_btn)

        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(12, 12, 12, 12)
        layout.addLayout(top)
        layout.addWidget(self.summary)
        layout.addWidget(self.filter)
        layout.addWidget(self.tree, 1)

    # ---- data -----------------------------------------------------------

    def set_rules(self, rules: RuleSet):
        self.rules = rules
        self._mark_dirty()

    def set_processes(self, processes: Dict[int, dict]):
        self._processes = dict(processes or {})
        self._mark_dirty()

    def set_sockets(self, rows: List[dict]):
        self._sockets = [r for r in rows or [] if r.get("lifecycle") != "closed"]
        self._mark_dirty()

    def set_listeners(self, listeners: List[dict]):
        self._listeners = list(listeners or [])
        self._mark_dirty()

    def set_frozen(self, on: bool):
        self._frozen = bool(on)
        if not on:
            self._mark_dirty()

    def _mark_dirty(self):
        self._dirty = True
        if self.isVisible() and not self._frozen:
            self.rebuild()

    def showEvent(self, e):
        super().showEvent(e)
        if self._dirty and not self._frozen:
            self.rebuild()

    # ---- presentation ---------------------------------------------------

    @staticmethod
    def _key(item: QtWidgets.QTreeWidgetItem) -> str:
        return str(item.data(0, ProcessTreeTab.KEY_ROLE) or "")

    def _socket_flags(self, sock: dict) -> List[str]:
        flags = [f"⚑{lbl}" for lbl in self.rules.match(sock)]
        flags += [f"✗{lbl}" for lbl in sock.get("exe_flags") or []]
        return flags

    def _node_flags(self, node: dict) -> List[str]:
        return ([f"✗{lbl}" for lbl in node["exe_flags"]]
                + [f"⚠{lbl}" for lbl in node.get("observations") or []])

    @staticmethod
    def _mark_lineage(nodes: List[dict], chain: List[str] = ()):
        """Give every node the observations its ancestry earns it — today,
        a shell somewhere under a network service."""
        for node in nodes:
            names = list(chain) + [node["name"]]
            node["observations"] = shell_under_service(names) if node["pid"] else []
            ProcessTreeTab._mark_lineage(node["children"], names)

    def _flagged(self, node: dict) -> bool:
        """This process, or anything under it, carries a flag."""
        if (node["exe_flags"] or node.get("observations")
                or any(self._socket_flags(s) for s in node["sockets"])):
            return True
        return any(self._flagged(c) for c in node["children"])

    def _matches(self, node: dict, needle: str) -> bool:
        hay = " ".join([node["name"], str(node["pid"]), node["user"], node["executable"],
                        node["cmdline"]] + [f"{s.get('ip')}:{s.get('port')} {s.get('host', '')}"
                                            for s in node["sockets"]]
                       + [f"{s.get('ip')}:{s.get('port')}" for s in node["listeners"]])
        return needle in hay.lower()

    def _visible(self, node: dict, needle: str, flagged_only: bool) -> bool:
        if any(self._visible(c, needle, flagged_only) for c in node["children"]):
            return True
        if flagged_only and not (node["exe_flags"] or node.get("observations")
                                 or any(self._socket_flags(s) for s in node["sockets"])):
            return False
        return not needle or self._matches(node, needle)

    def rebuild(self):
        roots = build_process_tree(self._processes, self._sockets, self._listeners)
        self._mark_lineage(roots)
        needle = self.filter.text().strip().lower()
        flagged_only = self.flagged_only.isChecked()
        bar = self.tree.verticalScrollBar()
        scroll = bar.value()
        self.tree.setUpdatesEnabled(False)
        self.tree.clear()
        shown = [0, 0]

        def add(parent, node):
            if not self._visible(node, needle, flagged_only):
                return
            shown[0] += 1
            item = QtWidgets.QTreeWidgetItem(parent)
            key = f"proc:{node['pid']}:{node['started']:.0f}"
            item.setData(0, self.KEY_ROLE, key)
            item.setText(self.C_NAME, node["name"])
            item.setText(self.C_PID, str(node["pid"]) if node["pid"] != UNATTRIBUTED_PID else "—")
            item.setText(self.C_USER, node["user"])
            count = node["total_sockets"]
            listen = node["total_listeners"]
            item.setText(self.C_COUNT, f"{count}" + (f" +{listen}L" if listen else ""))
            item.setText(self.C_DETAIL, node["executable"] or node["cmdline"])
            item.setText(self.C_FLAGS, " ".join(self._node_flags(node)))
            tip = [f"{node['name']}  pid {node['pid']}  ppid {node['ppid'] or '—'}",
                   f"user: {node['user'] or 'unknown'}",
                   f"binary: {node['executable'] or 'unavailable'}",
                   f"started: {_stamp(node['started']) if node['started'] else 'unknown'}"]
            if node["cmdline"]:
                tip.append(f"cmdline: {node['cmdline']}")
            if node["exe_flags"]:
                tip.append("binary integrity: " + ", ".join(node["exe_flags"]))
            item.setToolTip(self.C_NAME, "\n".join(tip))
            colour = AMBER if node["exe_flags"] or node["observations"] else (PHOSPHOR if count or listen else PHOSPHOR_DIM)
            for col in range(len(self.COLS)):
                item.setForeground(col, QtGui.QBrush(colour))
            for child in node["children"]:
                add(item, child)
            # An ancestor kept only as context for a matching descendant does
            # not list its own sockets: they are not what was searched for.
            if needle and not self._matches(node, needle):
                item.setExpanded(key not in self._collapsed)
                return
            for listener in node["listeners"]:
                leaf = QtWidgets.QTreeWidgetItem(item)
                port = int(listener.get("port", 0) or 0)
                svc = port_service(port)
                leaf.setText(self.C_NAME, f"◁ LISTEN {str(listener.get('proto', '')).upper()}")
                leaf.setText(self.C_DETAIL, f"{listener.get('ip', '')}:{port}"
                             + (f" ({svc})" if svc else "")
                             + f" · {listener.get('exposure', '?')}")
                leaf.setText(self.C_FLAGS, str(listener.get("note", "") or ""))
                leaf.setData(0, self.KEY_ROLE, f"listen:{listener.get('proto')}:{port}")
                world = listener.get("exposure") == "WORLD"
                for col in range(len(self.COLS)):
                    leaf.setForeground(col, QtGui.QBrush(AMBER if world and listener.get("note")
                                                         else PHOSPHOR_DIM))
            for sock in node["sockets"]:
                flags = self._socket_flags(sock)
                if flagged_only and not flags:
                    continue
                shown[1] += 1
                leaf = QtWidgets.QTreeWidgetItem(item)
                port = int(sock.get("port", 0) or 0)
                svc = port_service(port)
                leaf.setText(self.C_NAME, f"▷ {str(sock.get('proto', '')).upper()} "
                                          f"{str(sock.get('state', '') or '')}".rstrip())
                where = sock.get("host") or sock.get("location") or ""
                leaf.setText(self.C_DETAIL, f"{sock.get('ip')}:{port}"
                             + (f" ({svc})" if svc else "") + (f" · {where}" if where else ""))
                leaf.setText(self.C_FLAGS, " ".join(flags))
                leaf.setData(0, self.KEY_ROLE, f"sock:{sock.get('connection_id', '')}")
                leaf.setToolTip(self.C_DETAIL, "\n".join(filter(None, [
                    f"local {sock.get('local_ip', '')}:{sock.get('local_port', '')}",
                    f"first seen {_stamp(sock['first_seen'])}" if sock.get("first_seen") else "",
                    str(sock.get("asn", "") or "")])))
                colour = RED if any(f.startswith("⚑") for f in flags) else (
                    AMBER if flags else PHOSPHOR)
                for col in range(len(self.COLS)):
                    leaf.setForeground(col, QtGui.QBrush(colour))
            item.setExpanded(key not in self._collapsed)

        for root in roots:
            add(self.tree, root)
        self.tree.setUpdatesEnabled(True)
        bar.setValue(scroll)
        self._dirty = False
        self.updated_at = time.time()
        owners = sum(1 for p in self._processes.values() if p)
        self.summary.setText(
            f"{len(self._sockets)} open socket(s) · {len(self._listeners)} listener(s) · "
            f"{owners} process(es) incl. ancestors · {shown[0]} shown · "
            f"updated {time.strftime('%H:%M:%S', time.localtime(self.updated_at))}")

    def _expand_all(self):
        self._collapsed.clear()
        self.tree.expandAll()

    def _collapse_all(self):
        it = QtWidgets.QTreeWidgetItemIterator(self.tree)
        while it.value():
            item = it.value()
            if self._key(item).startswith("proc:"):
                self._collapsed.add(self._key(item))
            it += 1
        self.tree.collapseAll()

    def _on_double_click(self, item: QtWidgets.QTreeWidgetItem, _col: int):
        if self._key(item).startswith("proc:") and item.text(self.C_PID) != "—":
            self.drillDown.emit("process", item.text(self.C_NAME))

    def item_count(self) -> int:
        count = 0
        it = QtWidgets.QTreeWidgetItemIterator(self.tree)
        while it.value():
            count += 1
            it += 1
        return count

    def find_item(self, text: str, column: int = 0) -> Optional[QtWidgets.QTreeWidgetItem]:
        found = self.tree.findItems(text, Qt.MatchFlag.MatchExactly | Qt.MatchFlag.MatchRecursive, column)
        return found[0] if found else None
