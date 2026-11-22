"""The main window and GUI entry point."""
import os
import sys
import time
from typing import Dict, List, Optional, Tuple

import psutil
from PyQt6 import QtCore, QtGui, QtWidgets
from PyQt6.QtCore import Qt

from blackice.core import geo
from blackice import APP_BUILD, APP_NAME, APP_VERSION
from blackice.core.detect import ParentageBaseline, ProcessBaseline, SocketHealthMonitor, UploadMonitor
from blackice.core.proctraffic import attribution_summary
from blackice.core.rules import RuleSet, WATCHLIST_TEMPLATE, default_watchlist_path
from blackice.core.dnswatch import DnsMonitor, DomainCache
from blackice.core.findings import FindingsRegistry
from blackice.core.sockevents import SocketEventMonitor
from blackice.core.store import SessionStore
from blackice.core.util import EXPOSURE_WORLD, is_notable_listener, is_virtual_nic, resource_path
from blackice.ui.config import AppConfig
from blackice.ui.contacts_tab import ConnectionsTab, WatchlistDialog
from blackice.ui.dashboard import BlackIceDashboard
from blackice.ui.findings_tab import FindingsTab
from blackice.ui.history_tab import HistoryTab
from blackice.ui.listeners_tab import ListenersTab
from blackice.ui.proctree_tab import ProcessTreeTab
from blackice.ui.map_tab import HAVE_WEBENGINE, MapTab, QtWebEngineWidgets
from blackice.ui.stats_tab import StatsTab
from blackice.ui.theme import HackerFont, fit_to_screen, is_compact, tray_icon
from blackice.ui.widgets import MonitoringHealthIndicator
from blackice.ui.workers import ConnScanner, RDnsResolver, StoreWriter, ThreadBridge, TrafficPoller


class MainWindow(QtWidgets.QMainWindow):

    SAMPLE_PERIOD = 60.0

    def __init__(self, config: Optional[AppConfig] = None,
                 store: Optional[SessionStore] = None):
        super().__init__()
        self.cfg = config if config is not None else AppConfig()
        self.store = store if store is not None else SessionStore()
        self.setWindowTitle(f"{APP_NAME} v{APP_VERSION} ({APP_BUILD}) — Traffic Visualizer")
        self.compact = is_compact()
        fit_to_screen(self, 1200, 780)
        self.setMinimumSize(320, 240)

        self.setStyleSheet("""
            QMainWindow { background: #050a06; }
            QTabWidget::pane { border: 1px solid #0b2a12; }
            QTabBar::tab {
                background: #07100a; color: #00aa44; padding: 10px 14px;
                border: 1px solid #0b2a12; border-bottom: none;
                font-family: "DejaVu Sans Mono";
            }
            QTabBar::tab:selected { color: #00ff66; }
        """)

        self.tabs = QtWidgets.QTabWidget()
        self.tabs.setUsesScrollButtons(True)
        self.tabs.setElideMode(Qt.TextElideMode.ElideNone)
        if self.compact:
            self.tabs.tabBar().setStyleSheet(
                "QTabBar::tab { padding: 4px 7px; font-size: 9pt; }"
                "QTabBar::scroller { width: 20px; }")
        self.setCentralWidget(self.tabs)

        self.dash = BlackIceDashboard()
        self.conns = ConnectionsTab()
        self.listen = ListenersTab()
        self.map = MapTab()
        self.map.set_store(self.store)
        self.stats = StatsTab()
        self.history = HistoryTab(self.store)
        self.findings = FindingsRegistry()
        self.find_tab = FindingsTab(self.findings)
        self.procs = ProcessTreeTab()

        self.tabs.addTab(self.dash, "BLACK ICE")
        self.tabs.addTab(self.conns, "CONTACTS")
        self.tabs.addTab(self.listen, "LISTEN")
        self.tabs.addTab(self.procs, "PROCS")
        self.tabs.addTab(self.map, "MAP")
        self.tabs.addTab(self.stats, "STATS")
        self.tabs.addTab(self.history, "HISTORY")
        self.tabs.addTab(self.find_tab, self.FINDINGS_TAB)
        # The database keeps filling while another tab is in front, so the
        # counts this tab last drew go stale the moment you look away.
        self.tabs.currentChanged.connect(self._on_tab_changed)

        self.dash.set_config_enabled(self.cfg.enabled)
        self.dash.configToggled.connect(self._on_config_toggled)
        self.dash.historyToggled.connect(self._on_history_toggled)
        self.dash.hideVirtualToggled.connect(self._on_hide_virtual)
        self.dash.freezeToggled.connect(self._on_freeze)
        self.dash.trayToggled.connect(self._on_tray_toggled)
        self.dash.scanIntervalChanged.connect(self._on_scan_interval)
        self.dash.fxChanged.connect(lambda level: self.cfg.set("dash/fx", level))

        self.dash.snapshotRequested.connect(lambda: self._snapshot(self.dash, "blackice_dashboard"))
        self.conns.snapshotRequested.connect(lambda: self._snapshot(self.conns, "blackice_contacts"))
        self.listen.snapshotRequested.connect(lambda: self._snapshot(self.listen, "blackice_listeners"))
        self.map.snapshotRequested.connect(lambda: self._snapshot(self.map, "blackice_map"))
        self.map.externalLookup.connect(lambda msg: self.dash.set_event(f"[~] {msg}"))
        self.stats.snapshotRequested.connect(lambda: self._snapshot(self.stats, "blackice_stats"))
        self.stats.drillDown.connect(self._on_drill_down)
        self.procs.snapshotRequested.connect(lambda: self._snapshot(self.procs, "blackice_procs"))
        self.procs.drillDown.connect(self._on_drill_down)
        self.history.snapshotRequested.connect(lambda: self._snapshot(self.history, "blackice_history"))
        self.history.csvExportRequested.connect(self._export_history)
        self.conns.csvExportRequested.connect(self._export_csv)
        self.listen.csvExportRequested.connect(self._export_listeners)
        self.listen.listenersOpened.connect(self._on_listeners_opened)
        self.listen.listenersClosed.connect(self._on_listeners_closed)
        self.conns.alertRaised.connect(self._on_alert)
        self.conns.watchlistAppendRequested.connect(self.append_watchlist)
        self.conns.whoisRequested.connect(self._open_whois)
        self.conns.rules_btn.clicked.connect(lambda: self.reload_rules(announce=True))
        self.conns.rulesEditRequested.connect(self.edit_watchlist)
        self.conns.anomalyNoticed.connect(self._on_anomaly)
        self.conns.findingsRaised.connect(self._on_findings)
        self.find_tab.changed.connect(self._on_findings_reviewed)
        self.find_tab.drillDown.connect(self._on_drill_down)
        self.find_tab.watchlistAppendRequested.connect(self.append_watchlist)
        self.find_tab.snapshotRequested.connect(lambda: self._snapshot(self.find_tab, "blackice_findings"))
        self.find_tab.csvExportRequested.connect(self._export_findings)
        self.history.forgotten.connect(self._on_history_forgotten)

        self.watchlist_path = default_watchlist_path()
        self.reload_rules()

        self.rdns = RDnsResolver()
        self.rdns.resolved.connect(self._on_host_resolved)
        self.rdns.fcrdns.connect(self.conns.set_fcrdns)
        self.rdns.start()
        self.conns.resolveRequested.connect(self.rdns.request)

        self.poller = TrafficPoller(interval=1.0)
        self.poller.traffic.connect(self._on_traffic)
        self.poller.start()

        self.writer = StoreWriter(self.store, self)
        self.writer.failed.connect(lambda msg: self.dash.set_event(f"[!] history write failed: {msg}"))
        self.writer.start()
        self._peer_bytes_seen: Dict[str, Tuple[int, int]] = {}
        self.scanner = ConnScanner(interval=3.0, rdns=self.rdns.cache)
        self.scanner.points.connect(self._on_points)
        self.scanner.listeners.connect(self._on_listeners)
        self.scanner.states.connect(self._on_states)
        self.scanner.scanStats.connect(self._on_scan_stats)
        self.monitor_health = MonitoringHealthIndicator(self)
        self.statusBar().addWidget(self.monitor_health, 1)
        self.scanner.scanFailed.connect(self.monitor_health.record_failure)
        self.scanner.lifecycles.connect(self._on_lifecycles)
        self.scanner.lifecycles.connect(self.procs.set_sockets)
        self.scanner.processes.connect(self.procs.set_processes)
        self.scanner.listeners.connect(self.procs.set_listeners)
        self.scanner.event.connect(self.dash.set_event)
        self.scanner.procIo.connect(self.stats.set_proc_io)
        self.scanner.procIo.connect(self._on_proc_io)
        self._proc_bytes_seen: Dict[str, Tuple[int, int]] = {}
        self.uploads = UploadMonitor()
        self.scanner.peerIo.connect(self.conns.set_peer_io)
        self.scanner.peerIo.connect(self._on_peer_io)
        # Names programs actually looked up (systemd-resolved; root only) and
        # sockets that lived between two scans (kernel close events).
        self.domains = DomainCache()
        self.dns_bridge = ThreadBridge(self)
        self.dns_bridge.pair.connect(self.conns.set_domain)
        self.dns_bridge.text.connect(self._on_dns_state)
        self.dns = DnsMonitor(self.domains, on_answer=self.dns_bridge.emit_pair,
                              on_state=self.dns_bridge.emit_text)
        self.scanner.domains = self.domains
        self.sock_events = SocketEventMonitor()
        self.scanner.events = self.sock_events
        if os.environ.get("BLACKICE_NO_MONITORS") != "1":
            self.dns.start()
            self.sock_events.start()
        self.dash.set_status("CLOSE EVENTS", "ss -E" if SocketEventMonitor.available() else "OFF")
        self.scanner.start()

        self.dash.set_status("GEOIP", (
            "CITY+ASN" if (geo._geoip_reader is not None and geo.HAVE_ASN)
            else "CITY" if geo._geoip_reader is not None else "OFF"))
        if self.scanner.proc_io.enabled:
            self.dash.set_status("PROC BYTES", "ss (TCP)")
            self.dash.set_event(
                "[*] per-process byte accounting online (ss, TCP only)")
        else:
            self.dash.set_status("PROC BYTES", "OFF")
            self.dash.set_event(
                f"[*] per-process bytes unavailable ({self.scanner.proc_io.error})"
                " — top talkers fall back to endpoint counts")
        self.dash.set_status("HISTORY", "ON" if self.store.enabled else "OFF")

        self.health = SocketHealthMonitor()
        self._frozen = False
        self.tray: Optional[QtWidgets.QSystemTrayIcon] = None
        self._quitting = False
        self._tray_hint_shown = False
        self._scope = ""
        self._scope_noted = False
        self._alerts = 0
        self._alerts_muted = 0
        self._alert_seen: Dict[Tuple[str, str], float] = {}
        self._alert_endpoints: set = set()
        self._sample_rx = 0.0
        self._sample_tx = 0.0
        self._sample_n = 0
        self._sample_flushed = time.time()

        self.dash.set_event("[*] boot sequence complete")
        self.dash.set_event("[*] traffic sensors online")
        self.dash.set_event("[*] net trace scanner armed")
        self.dash.set_event(f"[*] {APP_NAME} v{APP_VERSION} ({APP_BUILD}) initialized (PyQt6)")

        self._ui_timer = QtCore.QTimer(self)
        self._ui_timer.timeout.connect(self._ui_tick)
        self._ui_timer.start(5000)

        if self.cfg.enabled:
            self.restore_state()
            self.dash.set_event(f"[*] config restored ← {self.cfg.path}")

    # ---- optional configuration persistence -----------------------------

    def reload_rules(self, announce: bool = False):
        """(Re)read the watchlist. Applied retroactively to rows already on
        screen, so editing the file while the app runs actually means
        something."""
        rules = RuleSet.load(self.watchlist_path)
        self.conns.set_rules(rules)
        self.procs.set_rules(rules)
        self.history.set_rules(rules)
        for err in rules.errors:
            self.dash.set_event(f"[!] watchlist: {err}")
        for note in rules.notes:
            self.dash.set_event(f"[*] blocklist {note}")
        if announce or len(rules):
            self.dash.set_event(
                f"[*] watchlist: {rules.summary()} ← {self.watchlist_path}")
        return rules

    def append_watchlist(self, kind: str, value: str, label: str = ""):
        """Write one rule to the watchlist file and pick it up immediately."""
        line = " ".join(p for p in (kind, value, label) if p)
        try:
            os.makedirs(os.path.dirname(self.watchlist_path), exist_ok=True)
            fresh = not os.path.exists(self.watchlist_path)
            with open(self.watchlist_path, "a", encoding="utf-8") as f:
                if fresh:
                    f.write(WATCHLIST_TEMPLATE)
                f.write(line + "\n")
        except OSError as e:
            self.dash.set_event(f"[!] could not write watchlist: {e}")
            return
        self.dash.set_event(f"[*] watchlist += {line}")
        self.reload_rules()

    def edit_watchlist(self) -> bool:
        """Open the rule editor; a save is applied retroactively at once."""
        dialog = WatchlistDialog(self.watchlist_path, self)
        if dialog.exec() != QtWidgets.QDialog.DialogCode.Accepted or not dialog.saved:
            if dialog.error:
                self.dash.set_event(f"[!] could not write watchlist: {dialog.error}")
            return False
        self.dash.set_event(f"[*] watchlist saved → {self.watchlist_path}")
        self.reload_rules(announce=True)
        return True

    def _open_whois(self, ip: str):
        """Explicit, user-initiated, and named as external in the menu: this
        hands the address to a third-party lookup service."""
        if not ip:
            return
        url = QtCore.QUrl(f"https://www.whois.com/whois/{ip}")
        QtGui.QDesktopServices.openUrl(url)
        self.dash.set_event(f"[*] WHOIS lookup opened in browser for {ip}")

    ALERT_REPEAT_SECONDS = 60.0

    #: which contact column each rollup field is actually stored in
    DRILL_COLUMNS = {
        "ip": (ConnectionsTab.C_IP, True),
        "process": (ConnectionsTab.C_PROCESS, False),
        "asn": (ConnectionsTab.C_ASN, False),
        # There is no Country column; the code is the tail of Location, so it
        # has to match as a whole word or "DE" also finds Delhi.
        "country": (ConnectionsTab.C_LOCATION, True),
    }

    def _on_drill_down(self, field: str, value: str):
        column, whole_word = self.DRILL_COLUMNS.get(field, (-1, False))
        self.conns.filter_to(value, column, whole_word)
        self.tabs.setCurrentWidget(self.conns)
        self.dash.set_event(f"[*] contacts filtered to {field} = {value}")

    def _on_tray_toggled(self, on: bool):
        """Put the app in the tray so closing the window stops the window,
        not the watching."""
        if not on:
            self._teardown_tray()
            self.dash.set_event("[*] tray disabled — closing the window will quit")
            self.cfg.set("window/tray", False)
            return
        if not QtWidgets.QSystemTrayIcon.isSystemTrayAvailable():
            self.dash.set_event("[!] no system tray on this desktop")
            self.dash.set_tray_enabled(False)
            return
        self.tray = QtWidgets.QSystemTrayIcon(tray_icon(), self)
        menu = QtWidgets.QMenu()
        menu.addAction("Show BLACK ICE", self._tray_show)
        freeze = menu.addAction("Freeze view")
        freeze.setCheckable(True)
        freeze.setChecked(self._frozen)
        freeze.toggled.connect(self.dash.freeze_btn.setChecked)
        menu.addSeparator()
        menu.addAction("Quit", self._tray_quit)
        self.tray.setContextMenu(menu)
        self.tray.activated.connect(self._on_tray_activated)
        self.tray.setToolTip(f"{APP_NAME} v{APP_VERSION}")
        self.tray.show()
        # Otherwise hiding the last window ends the process, which is the one
        # thing this toggle exists to prevent.
        app = QtWidgets.QApplication.instance()
        if app is not None:
            app.setQuitOnLastWindowClosed(False)
        self.cfg.set("window/tray", True)
        self.dash.set_event("[*] tray enabled — closing the window keeps watching")

    def _teardown_tray(self):
        if self.tray is not None:
            self.tray.hide()
            self.tray.deleteLater()
            self.tray = None
        app = QtWidgets.QApplication.instance()
        if app is not None:
            app.setQuitOnLastWindowClosed(True)

    def _tray_show(self):
        self.showNormal()
        self.raise_()
        self.activateWindow()

    def _tray_quit(self):
        self._quitting = True
        self.close()
        app = QtWidgets.QApplication.instance()
        if app is not None:
            app.quit()

    def _on_tray_activated(self, reason):
        if reason == QtWidgets.QSystemTrayIcon.ActivationReason.Trigger:
            self._tray_show() if self.isHidden() else self.hide()

    def _refresh_tray(self):
        if self.tray is None:
            return
        # The pip follows open findings, so acknowledging them puts it out;
        # before this it stayed red until the app was restarted.
        self.tray.setIcon(tray_icon(self.findings.needs_attention()))
        self.tray.setToolTip(
            f"{APP_NAME} — {self.conns.model.rowCount()} contacts, "
            f"{len(self._alert_endpoints)} flagged, "
            f"{self.findings.counts()['open']} open finding(s)")

    def _on_freeze(self, on: bool):
        """Hold the view still.

        What stops is everything that moves under the reader: the tables,
        the waveform, the graphs, the socket bar, the map. What carries on
        is everything that would be corrupted or lost by a gap — recording,
        the rhythm and socket-health measurements — plus the event log and
        the alert banner, because those are the channel telling you why you
        wanted it still in the first place."""
        self._frozen = bool(on)
        self.procs.set_frozen(self._frozen)
        self.dash.set_status("VIEW", "FROZEN" if on else "LIVE")
        self.dash.set_event(
            "[*] view FROZEN — scanning and recording continue" if on
            else "[*] view live again")

    def _on_scan_interval(self, secs: float):
        self.scanner.set_interval(secs)
        self.monitor_health.refresh(secs)
        self.cfg.set("dash/scan_interval", float(secs))
        self.dash.set_event(f"[*] socket scan interval set to {secs:g}s")

    def _on_listeners(self, listeners: list):
        if self._frozen:
            # Not just skipped: the tab keeps the previous inventory as its
            # diff baseline, so whatever opened during the freeze is reported
            # the moment the view comes back.
            return
        self.listen.set_listeners(listeners)

    def _on_tab_changed(self, index: int):
        if self.tabs.widget(index) is self.history:
            self.history.refresh()

    # ---- findings -------------------------------------------------------

    FINDINGS_TAB = "FINDINGS"

    def _tab_name(self, index: int) -> str:
        """A tab's name without its badge ("FINDINGS · 3" -> "FINDINGS"), so
        a saved tab still restores when the count has changed."""
        return self.tabs.tabText(index).split(" · ", 1)[0]

    def _record_finding(self, kind: str, subject: str, label: str, process: str = "",
                        detail: Optional[dict] = None):
        self._on_findings([{"kind": kind, "subject": subject, "label": label,
                            "process": process, "detail": detail or {}}])

    def _on_findings(self, items: list):
        """Findings from the contact table arrive when it judges a contact.
        While the view is frozen the table judges nothing, so those findings
        land on the first sighting after the freeze; findings raised here
        (exposure, uploads, socket health) are recorded during a freeze too."""
        for item in items or ():
            self.findings.record(**item)
        if items:
            self._findings_changed()

    def _on_findings_reviewed(self):
        self._findings_changed()
        self._flush_findings()

    def _findings_changed(self):
        self.find_tab.refresh_if_visible()
        n = self.findings.counts()["open"]
        index = self.tabs.indexOf(self.find_tab)
        self.tabs.setTabText(index, f"{self.FINDINGS_TAB} · {n}" if n else self.FINDINGS_TAB)
        self._refresh_tray()

    def _flush_findings(self):
        """Changed findings to the database, batched (the 5 s tick, review
        actions, toggling history off and closing)."""
        if not self.store.enabled:
            return
        rows = self.findings.take_dirty()
        if rows:
            self.writer.submit("record_findings", rows)

    def _on_history_forgotten(self):
        """FORGET ALL deletes findings from disk; the in-memory copy goes
        too, or the next flush would write them straight back."""
        self.findings.clear()
        self._findings_changed()
        self.dash.set_event("[*] findings forgotten with the rest of history")

    def _export_findings(self):
        ts = time.strftime("%Y%m%d_%H%M%S")
        default = os.path.join(os.path.expanduser("~"), f"blackice_findings_{ts}.csv")
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Export Findings", default, "CSV (*.csv)")
        if not path:
            return
        try:
            self.find_tab.export_csv(path)
            self.dash.set_event(f"[*] findings CSV exported → {path}")
        except OSError as e:
            self.dash.set_event(f"[!] findings export failed: {e}")

    def _on_anomaly(self, endpoint: str, labels: str):
        """Behavioural observations are reported, not alarmed about: a
        software updater on a ten-minute timer is indistinguishable from a
        beacon, and only the person reading this knows which it is."""
        self.dash.set_event(f"[~] {endpoint} — {labels}")

    def _on_states(self, counts: Dict[str, int]):
        # Fed even while frozen: "climbing" is measured across samples, and a
        # hole in the series would hide exactly the trend it looks for.
        for message in self.health.feed(counts):
            self.dash.set_event(f"[!] {message}")
            self._record_finding("health", "socket table", message)
        if not self._frozen:
            self.dash.set_states(counts)

    def _on_scan_stats(self, stats: Dict[str, int]):
        """Keep the status line honest about how much of the socket table
        this process is allowed to attribute."""
        self.monitor_health.record_success(stats)
        scope = attribution_summary(stats)
        if scope != self._scope:
            self._scope = scope
            self.dash.set_status("SCOPE", scope)
        blank = int(stats.get("unattributed", 0) or 0)
        if blank and not self._scope_noted and not stats.get("elevated"):
            self._scope_noted = True
            self.dash.set_event(
                f"[*] {blank} of {stats.get('remote', 0)} remote sockets have no "
                "owning process — mapping a socket to a pid needs root for other "
                "users' processes, so those Process cells stay blank")

    def _on_listeners_opened(self, opened: List[dict]):
        """A port that was not open a moment ago is the closest thing this
        tool has to an intrusion signal, so it is louder than a contact."""
        for listener in filter(is_notable_listener, opened):
            line = ListenersTab.describe(listener)
            world = listener.get("exposure") == EXPOSURE_WORLD
            self.dash.set_event(f"[{'!' if world else '+'}] PORT OPENED  {line}")
        sensitive = [l for l in opened
                     if l.get("exposure") == EXPOSURE_WORLD and l.get("note")]
        if sensitive:
            self._on_alert(ListenersTab.describe(sensitive[0]),
                           "SENSITIVE PORT NOW REACHABLE FROM ANY INTERFACE")
        for listener in sensitive:
            self._record_finding(
                "exposure", f"{str(listener.get('proto', '')).upper()} "
                            f"{listener.get('ip')}:{listener.get('port')}",
                f"{listener.get('note')} REACHABLE FROM ANY INTERFACE",
                process=str(listener.get("process") or ""),
                detail={"pid": listener.get("pid"), "proto": listener.get("proto")})

    def _on_listeners_closed(self, closed: List[dict]):
        for listener in filter(is_notable_listener, closed):
            self.dash.set_event(f"[-] port closed  {ListenersTab.describe(listener)}")

    def _on_alert(self, endpoint: str, labels: str):
        """One watchlist rule matching a chatty CIDR used to repaint the
        banner and write a log line on every single scan, with a counter
        climbing forever. The same endpoint tripping the same rules is the
        same news, so it is only re-reported once a minute; what the banner
        shows is how many *distinct* endpoints have been hit."""
        now = time.time()
        signature = (endpoint, labels)
        last = self._alert_seen.get(signature)
        self._alert_seen[signature] = now
        if last is not None and now - last < self.ALERT_REPEAT_SECONDS:
            self._alerts_muted += 1
            return

        self._alert_endpoints.add(endpoint)
        self._alerts += 1
        self.dash.set_event(f"[!] ALERT {endpoint} — {labels}")
        suffix = f" (+{self._alerts_muted} repeats muted)" if self._alerts_muted else ""
        self.dash.set_alert(
            f"⚑ WATCHLIST: {len(self._alert_endpoints)} endpoint(s) flagged — "
            f"latest {endpoint} — {labels}{suffix}")

    def _on_host_resolved(self, ip: str, host: str):
        self.conns.set_host(ip, host)
        self.writer.submit("set_host", ip, host)

    def _on_hide_virtual(self, on: bool):
        self.poller.set_hide_virtual(on)
        self.cfg.set("dash/hide_virtual", bool(on))
        self.dash.set_event(
            f"[*] virtual interfaces {'excluded from' if on else 'included in'} totals")
        self._ui_tick()

    def _on_history_toggled(self, on: bool):
        self.cfg.set("history/enabled", bool(on))
        if not on:
            self._flush_findings()
            self.writer.drain()
            self.store.close()
            self.conns.set_baseline(None)
            self.conns.set_process_baseline(None)
            self.conns.set_parentage_baseline(None)
            self.uploads = UploadMonitor()
            self.dash.set_status("HISTORY", "OFF")
            self.history.set_store(self.store)
            self.map.set_store(self.store)
            self.dash.set_event("[*] history recording DISABLED")
            return
        if not self.store.open():
            self.dash.set_event(f"[!] history unavailable: {self.store.error}")
            self.dash.set_history_enabled(False)
            return
        self.dash.set_status("HISTORY", "ON")
        self.history.set_store(self.store)
        self.map.set_store(self.store)
        self.conns.set_baseline(self.store.baseline)
        profiles = ProcessBaseline(self.store.process_profiles())
        self.conns.set_process_baseline(profiles)
        parentage = ParentageBaseline(self.store.parent_profiles())
        self.conns.set_parentage_baseline(parentage)
        self.uploads = UploadMonitor(self.store.upload_profiles())
        # Earlier sessions' findings join this one's; everything is written
        # back so findings raised before the toggle are kept too.
        self.findings.merge(self.store.load_findings())
        self.findings.mark_all_dirty()
        self._flush_findings()
        self._findings_changed()
        contacts, samples = self.store.counts()
        learned = sum(1 for name in profiles.profiles if profiles.knows(name))
        self.dash.set_event(
            f"[*] history ENABLED → {self.store.path} "
            f"({contacts} contacts, {samples} samples, {len(self.store.baseline)} known hosts)")
        if learned:
            self.dash.set_event(
                f"[*] behavioural baseline: {learned} process(es) with enough "
                "history to judge — contacts outside their habits are flagged")

    def _on_config_toggled(self, on: bool):
        self.cfg.set_enabled(on)
        if on:
            # Persist immediately so the choice sticks even if the app is killed.
            self.save_state()
            self.dash.set_event(f"[*] config saving ENABLED → {self.cfg.path}")
        else:
            self.cfg.clear_state()
            self.dash.set_event("[*] config saving DISABLED (stored layout cleared)")

    def save_state(self):
        """Write window, layout and view state. A no-op while saving is off."""
        if not self.cfg.enabled:
            return
        header = self.conns.view.horizontalHeader()
        self.cfg.set("window/geometry", self.saveGeometry())
        # By name: an index silently points somewhere else once a tab is added.
        self.cfg.set("window/tab", self._tab_name(self.tabs.currentIndex()))
        self.cfg.set("dash/iface", self.dash.iface.currentText())
        self.cfg.set("stats/iface", self.stats.iface_combo.currentText())
        self.cfg.set("stats/window", int(self.stats.graph._window))
        self.cfg.set("contacts/header", header.saveState())
        self.cfg.set("contacts/sort_col", header.sortIndicatorSection())
        self.cfg.set("contacts/sort_order", header.sortIndicatorOrder().value)
        self.cfg.set("contacts/filter", self.conns.filter_edit.text())
        self.cfg.set("map/splitter", self.map.split.saveState())
        self.cfg.set("map/show_me", self.map.me_enable.isChecked())
        self.cfg.set("map/cluster", self.map.cluster_enable.isChecked())
        self.cfg.set("map/mode", self.map.mode())
        self.cfg.set("dash/fx", self.dash.fx_combo.currentText())
        self.cfg.set("dash/hide_virtual", self.dash.hide_virtual.isChecked())
        self.cfg.set("dash/scan_interval", self.dash.scan_interval())
        self.cfg.set("window/tray", self.tray is not None)
        self.cfg.set("history/enabled", self.store.enabled)
        self.cfg.set("listen/world_only", self.listen.world_only.isChecked())
        self.cfg.set("listen/header", self.listen.view.horizontalHeader().saveState())
        self.cfg.sync()

    def restore_state(self):
        """Apply saved state. A no-op while saving is off."""
        if not self.cfg.enabled:
            return

        geo = self.cfg.get("window/geometry", None, QtCore.QByteArray)
        if geo:
            self.restoreGeometry(geo)
            self._ensure_on_screen()

        tab = str(self.cfg.get("window/tab", "") or "")
        names = [self._tab_name(i) for i in range(self.tabs.count())]
        if tab in names:
            self.tabs.setCurrentIndex(names.index(tab))
        elif tab.isdigit():
            # Written by 0.17 and earlier, before PROCS existed.
            legacy = ["BLACK ICE", "CONTACTS", "LISTEN", "MAP", "STATS", "HISTORY"]
            if int(tab) < len(legacy):
                self.tabs.setCurrentIndex(names.index(legacy[int(tab)]))

        self._restore_combo(self.dash.iface, self.cfg.get("dash/iface", "", str))
        self._restore_combo(self.stats.iface_combo, self.cfg.get("stats/iface", "", str))

        rb = self.stats.win_buttons.get(self.cfg.get("stats/window", 0, int))
        if rb is not None:
            rb.setChecked(True)

        hdr_state = self.cfg.get("contacts/header", None, QtCore.QByteArray)
        header = self.conns.view.horizontalHeader()
        if hdr_state:
            header.restoreState(hdr_state)
        sort_col = self.cfg.get("contacts/sort_col", -1, int)
        if 0 <= sort_col < self.conns.model.columnCount():
            order = (Qt.SortOrder.DescendingOrder
                     if self.cfg.get("contacts/sort_order", 0, int) == 1
                     else Qt.SortOrder.AscendingOrder)
            self.conns.view.sortByColumn(sort_col, order)
        self.conns.filter_edit.setText(self.cfg.get("contacts/filter", "", str))

        self.dash.set_fx_level(self.cfg.get("dash/fx", "FULL", str))
        self.dash.hide_virtual.setChecked(self.cfg.get("dash/hide_virtual", False, bool))
        # Freeze is deliberately not restored: starting up already frozen
        # would look exactly like a tool that is not working.
        interval = self.cfg.get("dash/scan_interval", 3.0, float)
        self.dash.set_scan_interval(interval)
        self.scanner.set_interval(interval)
        if self.cfg.get("window/tray", False, bool):
            self.dash.tray_btn.setChecked(True)
        self.listen.world_only.setChecked(self.cfg.get("listen/world_only", False, bool))
        listen_hdr = self.cfg.get("listen/header", None, QtCore.QByteArray)
        if listen_hdr:
            self.listen.view.horizontalHeader().restoreState(listen_hdr)
        self.map.set_mode(self.cfg.get("map/mode", "OFFLINE", str))
        self.map.cluster_enable.setChecked(self.cfg.get("map/cluster", True, bool))
        # Recording is a deliberate act, so it is restored the same way the
        # button turns it on — including the "could not open" path.
        self.dash.set_history_enabled(self.cfg.get("history/enabled", False, bool))
        if self.dash.history_btn.isChecked():
            self._on_history_toggled(True)

        split_state = self.cfg.get("map/splitter", None, QtCore.QByteArray)
        if split_state:
            self.map.split.restoreState(split_state)
        # Checking this kicks off a background locate, exactly as a click
        # would — which means a restored session reaches the network before
        # the user has touched anything. Saying so is the least it can do.
        if self.cfg.get("map/show_me", False, bool):
            self.dash.set_event("[*] 'show my location' was saved on — locating now")
            self.map.me_enable.setChecked(True)

    @staticmethod
    def _restore_combo(combo: QtWidgets.QComboBox, name: str):
        idx = combo.findText(name) if name else -1
        if idx >= 0:
            combo.setCurrentIndex(idx)

    def _ensure_on_screen(self):
        """A saved geometry can point at a monitor that is no longer attached."""
        frame = self.frameGeometry()
        if any(s.availableGeometry().intersects(frame)
               for s in QtGui.QGuiApplication.screens()):
            return
        screen = QtGui.QGuiApplication.primaryScreen()
        if screen is not None:
            fit_to_screen(self, 1200, 780)
            self.move(screen.availableGeometry().center() - self.rect().center())

    def _ui_tick(self):
        self.monitor_health.refresh(self.dash.scan_interval())
        try:
            names = list(psutil.net_io_counters(pernic=True).keys())
            if self.dash.hide_virtual.isChecked():
                names = [n for n in names if not is_virtual_nic(n)]
            nics = ["ALL"] + names
            for combo in (self.dash.iface, self.stats.iface_combo):
                self._refresh_combo(combo, nics)
        except Exception:
            pass
        if not self._frozen:
            self.stats.set_rollups(self.conns.points())
        if self.findings.expire_snoozes():
            self._findings_changed()
        self._flush_findings()
        self._refresh_tray()

    @staticmethod
    def _refresh_combo(combo: QtWidgets.QComboBox, items: List[str]):
        # Rebuild only on actual NIC changes so an open dropdown isn't closed
        # under the user every tick.
        current_items = [combo.itemText(i) for i in range(combo.count())]
        if current_items == items:
            return
        sel = combo.currentText()
        combo.blockSignals(True)
        combo.clear()
        combo.addItems(items)
        idx = combo.findText(sel)
        combo.setCurrentIndex(idx if idx >= 0 else 0)
        combo.blockSignals(False)
        if combo.currentText() != sel:
            # selection was lost (NIC vanished) — let listeners react
            combo.currentTextChanged.emit(combo.currentText())

    def _on_traffic(self, snap: dict):
        self._accumulate_sample(snap)
        if self._frozen:
            return
        self.dash.update_traffic(snap)
        self.stats.push_traffic(snap)

    def _accumulate_sample(self, snap: dict):
        """One row a minute, averaged. A row per second would put 86k rows a
        day into the database to say the same thing."""
        totals = snap.get("_totals", {})
        self._sample_rx += float(totals.get("rx_bps", 0.0))
        self._sample_tx += float(totals.get("tx_bps", 0.0))
        self._sample_n += 1
        now = time.time()
        if now - self._sample_flushed < self.SAMPLE_PERIOD or not self._sample_n:
            return
        if self.store.enabled:
            self.writer.submit("record_sample", now, self._sample_rx / self._sample_n,
                                     self._sample_tx / self._sample_n)
            self.writer.submit("touch_session", now)
        self._sample_rx = self._sample_tx = 0.0
        self._sample_n = 0
        self._sample_flushed = now

    @staticmethod
    def _deltas(totals, seen):
        """Since-startup totals -> increments since the last call."""
        deltas = {}
        for key, (rx, tx) in (totals or {}).items():
            prev_rx, prev_tx = seen.get(key, (0, 0))
            d_rx, d_tx = max(0, int(rx) - prev_rx), max(0, int(tx) - prev_tx)
            if d_rx or d_tx:
                deltas[key] = (d_rx, d_tx)
        return deltas, {k: (int(rx), int(tx)) for k, (rx, tx) in (totals or {}).items()}

    def _on_dns_state(self, state: str):
        self.dash.set_status("DNS NAMES", "resolved" if state == "live" else "OFF")
        if state == "live":
            self.dash.set_event("[*] DNS names online — contacts show the name that was looked up")
        elif state.startswith("unavailable"):
            self.dash.set_event(f"[*] DNS names {state} — the Host column shows PTR names only")

    def _on_proc_io(self, totals: Dict[str, Tuple[int, int]]):
        """Per-program hourly uploads: recorded for the baseline, and judged
        against it. Reported, not alarmed: a backup job is a big upload too."""
        deltas, self._proc_bytes_seen = self._deltas(totals, self._proc_bytes_seen)
        if not deltas or not self.store.enabled:
            return
        now = time.time()
        self.writer.submit("record_process_bytes", deltas, now)
        for finding in self.uploads.feed(deltas, now):
            if self.conns.rules.allowed({"process": finding["process"]}):
                continue
            self.dash.set_event(f"[~] {finding['label']}")
            self._record_finding("upload", finding["process"], finding["label"],
                                 process=finding["process"],
                                 detail={"sent": finding["sent"], "usual": finding["usual"]})

    def _on_peer_io(self, totals: Dict[str, Tuple[int, int]]):
        """Turn the scanner's since-startup byte totals into increments for
        the history database, so a restart neither loses nor double-counts."""
        deltas = {}
        for key, (rx, tx) in (totals or {}).items():
            prev_rx, prev_tx = self._peer_bytes_seen.get(key, (0, 0))
            d_rx, d_tx = max(0, int(rx) - prev_rx), max(0, int(tx) - prev_tx)
            if d_rx or d_tx:
                deltas[key] = (d_rx, d_tx)
        self._peer_bytes_seen = {k: (int(rx), int(tx)) for k, (rx, tx) in (totals or {}).items()}
        if deltas and self.store.enabled:
            self.writer.submit("record_bytes", deltas)

    def _on_lifecycles(self, rows: list):
        if self.store.enabled:
            self.writer.submit("record_lifecycles", rows)

    def _on_points(self, points: list):
        if self.store.enabled:
            self.writer.submit("record_contacts", points)
        if self._frozen:
            self.conns.observe_only(points)
            return
        self.map.push_points(points)
        self.conns.add_points(points)

    def _snapshot(self, widget: QtWidgets.QWidget, stem: str):
        ts = time.strftime("%Y%m%d_%H%M%S")
        default = os.path.join(
            os.path.expanduser("~"), f"{stem}_{ts}.png"
        )
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, "Save Snapshot", default, "PNG Image (*.png)"
        )
        if not path:
            return
        pix = self._grab_widget(widget)
        ok = pix.save(path, "PNG")
        if ok:
            self.dash.set_event(f"[*] snapshot saved → {path}")
        else:
            self.dash.set_event(f"[!] snapshot FAILED → {path}")

    def _grab_widget(self, widget: QtWidgets.QWidget) -> QtGui.QPixmap:
        # QWebEngineView renders in a separate GPU process, so QWidget.grab()
        # captures it as a black rectangle. Grab the on-screen pixels instead
        # when the widget hosts a web view; fall back to grab() elsewhere
        # (e.g. Wayland, where screen capture is denied).
        web = widget.findChild(QtWebEngineWidgets.QWebEngineView) if HAVE_WEBENGINE else None
        has_web = web is not None and web.isVisible()
        if has_web and widget.isVisible():
            handle = widget.window().windowHandle()
            screen = handle.screen() if handle else None
            if screen is not None:
                tl = widget.mapToGlobal(QtCore.QPoint(0, 0))
                pix = screen.grabWindow(0, tl.x(), tl.y(), widget.width(), widget.height())
                if not pix.isNull():
                    return pix
        return widget.grab()

    def _export_csv(self):
        ts = time.strftime("%Y%m%d_%H%M%S")
        default = os.path.join(os.path.expanduser("~"), f"blackice_contacts_{ts}.csv")
        path, selected = QtWidgets.QFileDialog.getSaveFileName(
            self, "Export Contacts", default, "CSV (*.csv);;JSON (*.json)"
        )
        if not path:
            return
        as_json = path.lower().endswith(".json") or "json" in (selected or "").lower()
        try:
            if as_json:
                if not path.lower().endswith(".json"):
                    path += ".json"
                self.conns.export_json(path)
            else:
                self.conns.export_csv(path)
            self.dash.set_event(
                f"[*] contacts {'JSON' if as_json else 'CSV'} exported → {path}")
        except OSError as e:
            self.dash.set_event(f"[!] export failed: {e}")

    def _export_history(self):
        ts = time.strftime("%Y%m%d_%H%M%S")
        default = os.path.join(os.path.expanduser("~"), f"blackice_history_{ts}.csv")
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, "Export Recorded History", default, "CSV (*.csv)")
        if not path:
            return
        try:
            self.history.export_csv(path)
            self.dash.set_event(f"[*] history CSV exported → {path}")
        except OSError as e:
            self.dash.set_event(f"[!] history export failed: {e}")

    def _export_listeners(self):
        ts = time.strftime("%Y%m%d_%H%M%S")
        default = os.path.join(os.path.expanduser("~"), f"blackice_listeners_{ts}.csv")
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, "Export Listening Sockets", default, "CSV (*.csv)"
        )
        if not path:
            return
        try:
            self.listen.export_csv(path)
            self.dash.set_event(f"[*] listeners CSV exported → {path}")
        except OSError as e:
            self.dash.set_event(f"[!] listeners export failed: {e}")

    def changeEvent(self, e):
        if e.type() == QtCore.QEvent.Type.WindowStateChange:
            minimized = bool(self.windowState() & Qt.WindowState.WindowMinimized)
            self.dash.set_fx_running(not minimized)
        super().changeEvent(e)

    @staticmethod
    def _shutdown_thread(thread: QtCore.QThread, stop):
        """Ask a worker to stop, then make sure it is actually gone.

        gethostbyaddr blocks until the resolver answers or gives up, which can
        outlast any wait() worth making the user sit through. A QThread still
        running when Python drops its last reference takes the whole process
        down with it, so an unresponsive worker is terminated rather than left
        to abort the exit."""
        try:
            stop()
            if thread.wait(1500):
                return
            thread.terminate()
            thread.wait(1500)
        except Exception:
            pass

    def closeEvent(self, e):
        if self.tray is not None and not self._quitting:
            # Closing the window is not closing the app while the tray is on.
            e.ignore()
            self.hide()
            if not self._tray_hint_shown:
                self._tray_hint_shown = True
                self.tray.showMessage(
                    APP_NAME, "Still watching. Right-click the tray icon to quit.",
                    QtWidgets.QSystemTrayIcon.MessageIcon.Information, 4000)
            return
        self._teardown_tray()
        try:
            self.save_state()
        except Exception as exc:  # never block shutdown on a config write
            print(f"[!] could not save config: {exc}", file=sys.stderr)
        for thread, stop in ((self.poller, self.poller.stop),
                             (self.scanner, self.scanner.stop),
                             (self.rdns, self.rdns.stop)):
            self._shutdown_thread(thread, stop)
        for monitor in (self.dns, self.sock_events):
            monitor.stop()
        # Last: whatever the scanner handed over before stopping gets written.
        self._flush_findings()
        self.writer.drain()
        self._shutdown_thread(self.writer, self.writer.stop)
        self.store.close()
        super().closeEvent(e)


def run_gui() -> int:
    """Start the window. GeoIP is initialised by the caller."""
    app = QtWidgets.QApplication(sys.argv)
    app.setApplicationName(APP_NAME)
    app.setApplicationDisplayName(APP_NAME)
    app.setApplicationVersion(APP_VERSION)
    app.setDesktopFileName("blackice_traffic")
    app.setFont(HackerFont.mono(10))

    icon_path = resource_path("icon.png", "icon.ico")
    if icon_path:
        app.setWindowIcon(QtGui.QIcon(icon_path))

    w = MainWindow()
    if icon_path:
        w.setWindowIcon(QtGui.QIcon(icon_path))
    if w.compact:
        # A handheld panel has no room for window chrome or free placement.
        w.showMaximized()
    else:
        w.show()
    return app.exec()
