"""Unusual parentage, upload signals, DNS names and kernel close events."""
import io
import json
import os
import shutil
import sqlite3
import sys
import tempfile
import time
import unittest
from unittest import mock

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ.setdefault("BLACKICE_NO_MONITORS", "1")
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from PyQt6 import QtCore, QtWidgets  # noqa: E402

# Before the QApplication: QtWebEngine (the MAP tab, when installed) must be
# imported first or it cannot share GL contexts.
from blackice.ui import map_tab  # noqa: E402,F401
from blackice.core import detect  # noqa: E402
from blackice.core.aggregate import ContactAggregator  # noqa: E402
from blackice.core.detect import (ParentageBaseline, UploadMonitor, shell_under_service,  # noqa: E402
                                  upload_to_new_destination)
from blackice.core.sensors.dnswatch import DnsMonitor, DomainCache, parse_monitor_line  # noqa: E402
from blackice.core.rules import RuleSet  # noqa: E402
from blackice.core.sensors.scanner import SocketScanner  # noqa: E402
from blackice.core.sensors.sockevents import SocketEventMonitor, parse_event_line  # noqa: E402
from blackice.core.store import SessionStore  # noqa: E402
from blackice.ui.contacts_tab import ConnectionsTab  # noqa: E402
from blackice.ui.proctree_tab import ProcessTreeTab  # noqa: E402

MB = 1024 * 1024  # human_bytes() is binary
_app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([sys.argv[0]])


def contact(**kw):
    row = {"ip": "8.8.8.8", "port": 443, "proto": "tcp", "ts": time.time(),
           "process": "curl", "pid": 4242, "process_started": 1.0,
           "asn": "AS15169 GOOGLE", "country": "US"}
    row.update(kw)
    return row


class TempDir(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="blackice-behaviour-")
        self.addCleanup(shutil.rmtree, self.tmp, True)

    def path(self, name):
        return os.path.join(self.tmp, name)

    def window(self, store=None):
        """A MainWindow on a throwaway config, torn down properly."""
        from blackice.ui.config import AppConfig
        from blackice.ui.mainwindow import MainWindow
        # Never the user's own ~/.config: the history toggle writes to it.
        cfg = AppConfig(QtCore.QSettings(self.path("c.ini"), QtCore.QSettings.Format.IniFormat))
        w = MainWindow(config=cfg, store=store or SessionStore(self.path("h.db")))
        w.watchlist_path = self.path("watchlist.txt")
        self.addCleanup(self._dispose, w)
        return w

    @staticmethod
    def _dispose(w):
        w.close()  # stops the scanner, poller, resolver and writer threads
        w.deleteLater()
        # DeferredDelete is not delivered outside a running event loop, and a
        # QWebEnginePage that outlives its profile crashes the interpreter.
        _app.processEvents()
        _app.sendPostedEvents(None, QtCore.QEvent.Type.DeferredDelete)


# ---------------------------------------------------------------- parentage

class TestShellUnderService(unittest.TestCase):
    def test_the_web_shell_shape(self):
        self.assertEqual(shell_under_service("systemd>nginx>sh>curl"), ["SHELL UNDER nginx"])
        self.assertEqual(shell_under_service(["systemd", "php-fpm8.2", "bash"]),
                         ["SHELL UNDER php-fpm8.2"])
        self.assertEqual(shell_under_service("systemd>postgres>postgres>sh"),
                         ["SHELL UNDER postgres"])

    def test_ordinary_shapes_are_quiet(self):
        for lineage in ("systemd>sshd>sshd>bash>curl", "systemd>cron>sh>curl",
                        "systemd>nginx>nginx", "lightdm>cinnamon>gnome-terminal>bash>git",
                        "systemd>node>sh>npm", "", None):
            self.assertEqual(shell_under_service(lineage), [], lineage)

    def test_a_shell_above_the_service_does_not_count(self):
        self.assertEqual(shell_under_service("bash>nginx>nginx"), [])

    def test_allow_rules_cannot_silence_it(self):
        rules = RuleSet.parse("allow process curl\n")
        point = contact(lineage="systemd>nginx>sh>curl")
        labels = ["SHELL UNDER nginx", "RU NEW FOR curl"]
        self.assertEqual(rules.filter_observations(point, labels), ["SHELL UNDER nginx"])


class TestParentageBaseline(unittest.TestCase):
    def baseline(self, hits=50):
        return ParentageBaseline({"curl": {"parents": {"cron", "bash"}, "hits": hits}})

    def test_a_new_parent_is_flagged(self):
        self.assertEqual(self.baseline().judge(contact(parent="nginx")),
                         ["NEW PARENT nginx>curl"])

    def test_usual_parents_unknown_programs_and_no_parent_are_quiet(self):
        b = self.baseline()
        self.assertEqual(b.judge(contact(parent="cron")), [])
        self.assertEqual(b.judge(contact(process="wget", parent="nginx")), [])
        self.assertEqual(b.judge(contact(parent="")), [])
        self.assertEqual(self.baseline(hits=3).judge(contact(parent="nginx")), [])


class TestParentageStore(TempDir):
    def test_one_hit_per_process_instance(self):
        store = SessionStore(self.path("h.db"))
        store.open()
        for _ in range(5):  # five sockets of one curl process
            store.record_contacts([contact(parent="cron", ip=f"8.8.8.{_}")])
        store.record_contacts([contact(parent="cron", pid=99)])
        store.record_contacts([contact(parent="nginx", pid=100)])
        profiles = store.parent_profiles()
        store.close()
        self.assertEqual(profiles["curl"]["hits"], 3)
        self.assertEqual(profiles["curl"]["parents"], {"cron", "nginx"})

    def test_a_v3_database_gains_the_new_tables(self):
        db = sqlite3.connect(self.path("h.db"))
        SessionStore._to_v1(db)
        SessionStore._to_v2(db)
        SessionStore._to_v3(db)
        db.execute("PRAGMA user_version = 3")
        db.commit()
        db.close()
        store = SessionStore(self.path("h.db"))
        self.assertTrue(store.open(), store.error)
        self.assertEqual(SessionStore.schema_version(store._db), SessionStore.SCHEMA_VERSION)
        tables = {r[0] for r in store._db.execute("SELECT name FROM sqlite_master")}
        self.assertTrue({"process_parents", "process_bytes"} <= tables)
        store.close()

    def test_forget_all_covers_the_new_tables(self):
        store = SessionStore(self.path("h.db"))
        store.open()
        store.record_contacts([contact(parent="cron")])
        store.record_process_bytes({"curl": (1, 2)}, now=1000.0)
        store.clear()
        self.assertEqual(store.parent_profiles(), {})
        self.assertEqual(store.upload_profiles(before=10 ** 10), {})
        store.close()


# ---------------------------------------------------------------- uploads

class TestUploadMonitor(unittest.TestCase):
    def monitor(self, hours=24, usual=1_000_000):
        return UploadMonitor({"rsync": [usual] * hours})

    def test_far_above_the_usual_hour_is_reported_once(self):
        m, now = self.monitor(), 3600 * 1000 + 10
        self.assertEqual(m.feed({"rsync": (0, 15 * MB)}, now), [])  # under FLOOR
        found = m.feed({"rsync": (0, 10 * MB)}, now + 60)
        self.assertEqual(len(found), 1)
        self.assertIn("UPLOAD 25.0 MB/h FROM rsync", found[0]["label"])
        self.assertEqual(m.feed({"rsync": (0, 50_000_000)}, now + 120), [])
        # a new clock hour starts counting afresh
        self.assertEqual(m.feed({"rsync": (0, 1)}, now + 3600), [])

    def test_floor_and_factor_both_apply(self):
        busy = UploadMonitor({"backup": [10_000_000] * 24})
        self.assertEqual(busy.feed({"backup": (0, 30 * MB)}, 3600.0), [])  # < 5x usual
        self.assertEqual(len(busy.feed({"backup": (0, 30 * MB)}, 3600.0)), 1)

    def test_no_history_means_no_judgement(self):
        self.assertEqual(self.monitor(hours=3).feed({"rsync": (0, 10 ** 9)}, 1.0), [])
        self.assertEqual(UploadMonitor().feed({"new": (0, 10 ** 9)}, 1.0), [])

    def test_hourly_buckets_round_trip_through_the_store(self):
        tmp = tempfile.mkdtemp()
        try:
            store = SessionStore(os.path.join(tmp, "h.db"))
            store.open()
            store.record_process_bytes({"rsync": (5, 100)}, now=3600 * 10 + 1)
            store.record_process_bytes({"rsync": (5, 50)}, now=3600 * 10 + 900)
            store.record_process_bytes({"rsync": (0, 7)}, now=3600 * 11 + 1)
            self.assertEqual(store.upload_profiles(before=3600 * 11), {"rsync": [150.0]})
            self.assertEqual(sorted(store.upload_profiles(before=3600 * 12)["rsync"]), [7.0, 150.0])
            store.close()
        finally:
            shutil.rmtree(tmp, ignore_errors=True)


class TestUploadToNewDestination(unittest.TestCase):
    def test_needs_both_size_and_novelty(self):
        big = 10 * MB
        self.assertEqual(upload_to_new_destination(contact(tx_bytes=big, new=True)),
                         ["UPLOAD TO NEW DESTINATION 10.0 MB"])
        self.assertTrue(upload_to_new_destination(
            contact(tx_bytes=big, anomaly=["AS1 NEW FOR curl"])))
        self.assertEqual(upload_to_new_destination(contact(tx_bytes=big)), [])
        self.assertEqual(upload_to_new_destination(
            contact(tx_bytes=detect.NEW_DESTINATION_FLOOR - 1, new=True)), [])

    def test_the_table_judges_it_as_bytes_arrive(self):
        tab = ConnectionsTab()
        tab.resolve_hosts = False
        tab.set_baseline(set())  # history on, nothing known: every public IP is NEW
        seen = []
        tab.anomalyNoticed.connect(lambda e, l: seen.append(l))
        tab.add_points([contact()])
        tab.set_peer_io({"tcp:8.8.8.8:443": (0, 12 * MB)})
        self.assertIn("⚠UPLOAD TO NEW DESTINATION 12.0 MB", tab.model.item(0, tab.C_FLAGS).text())
        self.assertEqual(seen, ["UPLOAD TO NEW DESTINATION 12.0 MB"])
        tab.set_peer_io({"tcp:8.8.8.8:443": (0, 13 * MB)})
        self.assertEqual(len(seen), 2)  # the size is in the label, so growth is news
        tab.deleteLater()


# ---------------------------------------------------------------- UI wiring

class TestParentageInTheUi(unittest.TestCase):
    def test_contacts_flag_shell_and_new_parent(self):
        tab = ConnectionsTab()
        tab.resolve_hosts = False
        tab.set_parentage_baseline(ParentageBaseline({"curl": {"parents": {"cron"}, "hits": 50}}))
        tab.add_points([contact(parent="sh", lineage="systemd>nginx>sh>curl")])
        flags = tab.model.item(0, tab.C_FLAGS).text()
        self.assertIn("⚠NEW PARENT sh>curl", flags)
        self.assertIn("⚠SHELL UNDER nginx", flags)
        self.assertIn("Started by: systemd → nginx → sh → curl",
                      tab.model.item(0, tab.C_PROCESS).toolTip())
        tab.set_rules(RuleSet.parse("allow process curl\n"))
        flags = tab.model.item(0, tab.C_FLAGS).text()
        self.assertNotIn("NEW PARENT", flags)
        self.assertIn("⚠SHELL UNDER nginx", flags)
        tab.deleteLater()

    def test_lineage_survives_a_rescan_without_it(self):
        tab = ConnectionsTab()
        tab.resolve_hosts = False
        tab.add_points([contact(lineage="systemd>cron>curl", parent="cron")])
        tab.add_points([contact()])
        self.assertEqual(tab.points()[0]["lineage"], "systemd>cron>curl")
        tab.deleteLater()

    def test_procs_tab_marks_the_shell_and_below(self):
        table = {1: {"pid": 1, "ppid": 0, "name": "systemd"},
                 10: {"pid": 10, "ppid": 1, "name": "nginx"},
                 20: {"pid": 20, "ppid": 10, "name": "sh"},
                 30: {"pid": 30, "ppid": 20, "name": "curl"}}
        tab = ProcessTreeTab()
        tab.set_processes(table)
        tab.set_sockets([{"pid": 30, "ip": "8.8.8.8", "port": 443, "connection_id": "c"}])
        tab.rebuild()
        self.assertEqual(tab.find_item("nginx").text(tab.C_FLAGS), "")
        self.assertIn("⚠SHELL UNDER nginx", tab.find_item("sh").text(tab.C_FLAGS))
        self.assertIn("⚠SHELL UNDER nginx", tab.find_item("curl").text(tab.C_FLAGS))
        tab.flagged_only.setChecked(True)
        tab.rebuild()
        self.assertIsNotNone(tab.find_item("curl"))
        tab.deleteLater()

    def test_the_scanner_attaches_lineage(self):
        scanner = SocketScanner()
        scanner.process_table = {1: {"name": "systemd", "ppid": 0},
                                 5: {"name": "cron", "ppid": 1},
                                 9: {"name": "curl", "ppid": 5}}
        point = {"pid": 9}
        scanner._annotate(point)
        self.assertEqual((point["parent"], point["lineage"]), ("cron", "systemd>cron>curl"))
        lonely = {"pid": 4}
        scanner._annotate(lonely)
        self.assertNotIn("parent", lonely)


class TestHeadlessParentage(unittest.TestCase):
    def test_aggregator_and_watch_report(self):
        from blackice.cli.headless import _integrity_report
        agg = ContactAggregator()
        agg.add([contact(lineage="systemd>apache2>bash>nc")])
        agg.add([contact()])
        self.assertIn("⚠SHELL UNDER apache2", agg.rows()[0]["flags"])
        out, seen = io.StringIO(), set()
        rows = [contact(lineage="systemd>apache2>bash>nc")]
        _integrity_report(rows, seen, False, out)
        _integrity_report(rows, seen, False, out)
        self.assertEqual(out.getvalue().count("[~] PARENTAGE"), 1)
        self.assertIn("apache2 → bash → nc", out.getvalue())


class TestMainWindowUploads(TempDir):
    def test_proc_io_is_recorded_and_judged_and_allow_rules_apply(self):
        store = SessionStore(self.path("h.db"))
        w = self.window(store)
        w.dash.history_btn.setChecked(True)
        self.assertTrue(store.enabled)
        w.engine.uploads = UploadMonitor({"rsync": [1_000_000] * 24, "sync": [1_000_000] * 24})
        w._on_proc_io({"rsync": (0, 30 * MB), "sync": (0, 30 * MB)})
        w.writer.drain()
        log = w.dash.log.toPlainText()
        self.assertIn("UPLOAD 30.0 MB/h FROM rsync", log)
        self.assertIn("UPLOAD 30.0 MB/h FROM sync", log)
        self.assertEqual(sum(store.upload_profiles(before=10 ** 10)["rsync"]), 30 * MB)
        w.conns.rules = RuleSet.parse("allow process sync\n")
        w.engine.uploads = UploadMonitor({"sync": [1_000_000] * 24})
        w._on_proc_io({"sync": (0, 60 * MB)})
        self.assertEqual(w.dash.log.toPlainText().count("FROM sync"), 1)
        w.dash.history_btn.setChecked(False)


# ---------------------------------------------------------------- DNS names

#: resolvectl monitor --json=short, shaped like systemd 255's
#: io.systemd.Resolve.Monitor SubscribeQueryResults replies
DNS_LINES = [
    '{"ready":true}',
    json.dumps({"state": "success", "rcode": 0,
                "question": [{"class": 1, "type": 1, "name": "updates.example.com"}],
                "answer": [
                    {"ifindex": 2, "rr": {"key": {"class": 1, "type": 5, "name": "updates.example.com"},
                                          "name": "edge.cdn.example.net"}, "raw": ""},
                    {"ifindex": 2, "rr": {"key": {"class": 1, "type": 1, "name": "edge.cdn.example.net"},
                                          "address": [93, 184, 216, 34]}, "raw": ""}]}),
    json.dumps({"state": "success",
                "question": [{"class": 1, "type": 28, "name": "v6.example.org."}],
                "answer": [{"rr": {"key": {"class": 1, "type": 28, "name": "v6.example.org"},
                                   "address": [32, 1, 13, 184] + [0] * 11 + [1]}}]}),
    json.dumps({"state": "failure", "rcode": 3,
                "question": [{"class": 1, "type": 1, "name": "nx.example"}]}),
    "not json",
]


class TestDnsNames(unittest.TestCase):
    def test_answers_map_to_the_queried_name(self):
        self.assertEqual(parse_monitor_line(DNS_LINES[1]), [("93.184.216.34", "updates.example.com")])
        self.assertEqual(parse_monitor_line(DNS_LINES[2]), [("2001:db8::1", "v6.example.org")])
        for line in (DNS_LINES[0], DNS_LINES[3], DNS_LINES[4], ""):
            self.assertEqual(parse_monitor_line(line), [])

    def test_cache_ages_and_is_bounded(self):
        cache = DomainCache(capacity=2, ttl=10)
        cache.put("1.1.1.1", "a", now=0)
        cache.put("2.2.2.2", "b", now=0)
        cache.put("3.3.3.3", "c", now=0)
        self.assertEqual(cache.get("1.1.1.1", now=1), "")
        self.assertEqual(cache.get("::ffff:3.3.3.3", now=1), "c")
        self.assertEqual(cache.get("3.3.3.3", now=11), "")

    def fake(self, *lines, code=0, err=""):
        script = ("import sys\n"
                  f"for line in {list(lines)!r}: print(line, flush=True)\n"
                  f"sys.stderr.write({err!r})\nsys.exit({code})\n")
        return [sys.executable, "-c", script]

    def test_the_monitor_streams_answers(self):
        got, states = [], []
        monitor = DnsMonitor(command=self.fake(*DNS_LINES), on_answer=lambda a, n: got.append((a, n)),
                             on_state=states.append)
        monitor.run()
        self.assertEqual(got, [("93.184.216.34", "updates.example.com"),
                               ("2001:db8::1", "v6.example.org")])
        self.assertEqual(states[0], "live")
        self.assertEqual(monitor.cache.get("93.184.216.34"), "updates.example.com")

    def test_permission_denied_says_root(self):
        monitor = DnsMonitor(command=self.fake(code=1, err="Failed to connect: Permission denied\n"))
        monitor.run()
        self.assertEqual(monitor.state, "unavailable: the resolved monitor needs root")
        missing = DnsMonitor(command=["/nonexistent/resolvectl"])
        missing.run()
        self.assertTrue(missing.state.startswith("unavailable"))

    def test_host_rules_and_the_table_use_the_domain(self):
        rules = RuleSet.parse("host .example.com EXAMPLE\n")
        self.assertEqual(rules.match(contact(domain="updates.example.com")), ["EXAMPLE"])
        tab = ConnectionsTab()
        tab.resolve_hosts = False
        tab.set_rules(rules)
        alerts = []
        tab.alertRaised.connect(lambda e, l: alerts.append(l))
        tab.add_points([contact(ip="93.184.216.34", host="edge.cdn.example.net")])
        tab.set_domain("93.184.216.34", "updates.example.com")
        cell = tab.model.item(0, tab.C_HOST)
        self.assertEqual(cell.text(), "updates.example.com")
        self.assertIn("PTR: edge.cdn.example.net", cell.toolTip())
        self.assertIn("⚑EXAMPLE", tab.model.item(0, tab.C_FLAGS).text())
        self.assertEqual(alerts, ["EXAMPLE"])
        tab.deleteLater()

    def test_the_scanner_stamps_known_domains(self):
        import collections
        Addr = collections.namedtuple("Addr", "ip port")
        Conn = collections.namedtuple("Conn", "fd family type laddr raddr status pid")
        scanner = SocketScanner()
        scanner.domains = DomainCache()
        scanner.domains.put("93.184.216.34", "updates.example.com")
        with mock.patch("psutil.net_connections", return_value=[
                Conn(1, 2, 1, Addr("10.0.0.2", 5000), Addr("93.184.216.34", 443), "ESTABLISHED", None)]):
            points, _l, _s = scanner.scan()
        self.assertEqual(points[0].domain, "updates.example.com")


# ---------------------------------------------------------------- close events

class TestCloseEvents(unittest.TestCase):
    def test_parsing(self):
        self.assertEqual(parse_event_line("tcp UNCONN 0 1 192.168.1.2:48918 1.1.1.1:81", 5.0),
                         {"proto": "tcp", "state": "UNCONN", "local_ip": "192.168.1.2",
                          "local_port": 48918, "ip": "1.1.1.1", "port": 81, "ts": 5.0})
        v6 = parse_event_line("tcp UNCONN 0 1 [::ffff:10.0.0.2]:5 [::ffff:8.8.8.8]:443")
        self.assertEqual((v6["local_ip"], v6["ip"]), ("10.0.0.2", "8.8.8.8"))
        self.assertEqual(parse_event_line("udp ESTAB 0 -1 10.0.0.2:5 34.1.2.3:*")["port"], 0)
        for line in ("UNCONN 0 -1 0.0.0.0:* 0.0.0.0:*", "tcp UNCONN 0 1 127.0.0.1:5 127.0.0.1:6",
                     "garbage", ""):
            self.assertIsNone(parse_event_line(line), line)

    def test_the_queue_is_bounded(self):
        m = SocketEventMonitor()
        m.MAX_QUEUED = 3
        for i in range(5):
            m.push({"i": i})
        self.assertEqual([e["i"] for e in m.drain()], [2, 3, 4])
        self.assertEqual((m.received, m.dropped), (5, 2))
        self.assertEqual(m.drain(), [])

    def test_the_monitor_reads_a_stream(self):
        script = ("print('tcp UNCONN 0 1 10.0.0.2:40000 1.1.1.1:443', flush=True)\n"
                  "print('UNCONN 0 -1 0.0.0.0:* 0.0.0.0:*', flush=True)\n")
        m = SocketEventMonitor(command=[sys.executable, "-c", script])
        m.run()
        self.assertEqual([(e["ip"], e["port"]) for e in m.drain()], [("1.1.1.1", 443)])

    def test_events_become_contacts_and_closed_lifetimes(self):
        import collections
        Addr = collections.namedtuple("Addr", "ip port")
        Conn = collections.namedtuple("Conn", "fd family type laddr raddr status pid")
        scanner = SocketScanner()
        m = SocketEventMonitor()
        scanner.events = m
        known = Conn(1, 2, 1, Addr("10.0.0.2", 41000), Addr("8.8.8.8", 443), "ESTABLISHED", os.getpid())
        listener_like = Conn(2, 2, 1, Addr("10.0.0.2", 42000), (), "SYN_SENT", os.getpid())
        with mock.patch("psutil.net_connections", return_value=[known, listener_like]):
            scanner.scan()
        m.push({"proto": "tcp", "state": "UNCONN", "local_ip": "10.0.0.2", "local_port": 41000,
                "ip": "8.8.8.8", "port": 443, "ts": 100.0})   # the scan already tracked it
        m.push({"proto": "tcp", "state": "UNCONN", "local_ip": "10.0.0.2", "local_port": 42000,
                "ip": "1.1.1.1", "port": 81, "ts": 101.0})    # lived between scans
        with mock.patch("psutil.net_connections", return_value=[]):
            points, _l, _s = scanner.scan()
        events = [p for p in points if p.source == "event"]
        self.assertEqual([(p.ip, p.port, p.ts, p.lifecycle) for p in events],
                         [("1.1.1.1", 81, 101.0, "opened")])
        self.assertEqual(events[0].pid, os.getpid())  # owner known from the earlier scan
        closed = [r for r in scanner.lifecycle_rows if r.get("source") == "event"]
        self.assertEqual((closed[0]["lifecycle"], closed[0]["closed_at"]), ("closed", 101.0))
        self.assertEqual(scanner.scan_stats["events"], 1)

    def test_event_sightings_feed_the_beacon_detector(self):
        tab = ConnectionsTab()
        tab.resolve_hosts = False
        for i in range(8):
            tab.add_points([contact(ip="45.90.28.1", ts=1000.0 + i * 120, lifecycle="opened",
                                    source="event")])
        self.assertIn("◷BEACON ~120s", tab.model.item(0, tab.C_FLAGS).text())
        tab.deleteLater()

    def test_unowned_events_and_the_per_scan_cap(self):
        scanner = SocketScanner()
        scanner.events = m = SocketEventMonitor()
        scanner.MAX_EVENTS_PER_SCAN = 2
        for i in range(3):
            m.push({"proto": "tcp", "state": "UNCONN", "local_ip": "10.0.0.2",
                    "local_port": 50000 + i, "ip": "1.1.1.1", "port": 81, "ts": 200.0 + i})
        with mock.patch("psutil.net_connections", return_value=[]):
            points, _l, _s = scanner.scan()
        events = [p for p in points if p.source == "event"]
        # The newest survive; no scan ever saw these sockets, so no owner.
        self.assertEqual([p.local_port for p in events], [50001, 50002])
        self.assertEqual({(p.pid, p.process) for p in events}, {(0, "")})


# ---------------------------------------------------------------- monitor edges

def sleeper(*lines, then=30):
    """A command that prints lines, then blocks like a live monitor."""
    script = (f"import sys, time\nfor line in {list(lines)!r}: print(line, flush=True)\n"
              f"time.sleep({then})\n")
    return [sys.executable, "-c", script]


def wait_for(predicate, timeout=5.0):
    deadline = time.time() + timeout
    while time.time() < deadline:
        if predicate():
            return True
        time.sleep(0.02)
    return False


class TestDnsMonitorEdges(unittest.TestCase):
    fake = TestDnsNames.fake

    def test_odd_records_are_ignored(self):
        from blackice.core.sensors.dnswatch import parse_monitor_record
        as_text = {"question": [{"type": 1, "name": "a.example"}],
                   "answer": [{"rr": {"key": {"type": 1}, "address": "::ffff:10.1.2.3"}}]}
        self.assertEqual(parse_monitor_record(as_text), [("10.1.2.3", "a.example")])
        short = {"question": [{"type": 1, "name": "a.example"}],
                 "answer": [{"rr": {"key": {"type": 1}, "address": [1, 2, 3]}}, "junk", {"rr": 5}]}
        self.assertEqual(parse_monitor_record(short), [])
        # No A/AAAA question: the record's own name is the fallback.
        bare = {"answer": [{"rr": {"key": {"type": 1, "name": "b.example."}, "address": [8, 8, 4, 4]}}]}
        self.assertEqual(parse_monitor_record(bare), [("8.8.4.4", "b.example")])
        self.assertEqual(parse_monitor_record(["not", "a", "dict"]), [])
        self.assertEqual(parse_monitor_line("{broken json"), [])

    def test_a_repeated_answer_is_reported_once(self):
        got = []
        monitor = DnsMonitor(command=self.fake(DNS_LINES[1], DNS_LINES[1]),
                             on_answer=lambda a, n: got.append(a))
        monitor.run()
        self.assertEqual((got, monitor.answers, len(monitor.cache)), (["93.184.216.34"], 1, 1))
        self.assertEqual(monitor.state, "stopped (exit 0)")

    def test_failures_before_any_output_say_why(self):
        monitor = DnsMonitor(command=self.fake(code=4, err="warming up\nNo such service\n"))
        monitor.run()
        self.assertEqual(monitor.state, "unavailable: No such service")
        silent = DnsMonitor(command=self.fake(code=2))
        silent.run()
        self.assertEqual(silent.state, "unavailable: exit 2")
        with mock.patch("subprocess.Popen", side_effect=OSError("no fork")):
            broken = DnsMonitor(command=[sys.executable])
            broken.run()
        self.assertEqual(broken.state, "unavailable: no fork")

    def test_stop_ends_a_live_stream_quietly(self):
        states = []
        monitor = DnsMonitor(command=sleeper(DNS_LINES[1]), on_state=states.append)
        monitor.start()
        self.assertTrue(wait_for(lambda: monitor.answers == 1))
        monitor.stop()
        monitor.join(5)
        self.assertFalse(monitor.is_alive())
        self.assertIsNotNone(monitor._proc.poll())
        self.assertEqual(states, ["live"])   # stopping is not reported as a failure
        DnsMonitor().stop()                  # never started: nothing to do


class TestSocketEventMonitorEdges(unittest.TestCase):
    def test_lines_without_a_netid_column(self):
        self.assertEqual(parse_event_line("ESTAB 0 0 10.0.0.2:5000 8.8.8.8:53", 1.0)["proto"], "udp")
        self.assertIsNone(parse_event_line("tcp UNCONN 0 1 10.0.0.2:5000"))

    def test_unavailable_and_exit_states(self):
        missing = SocketEventMonitor(command=["/nonexistent/ss"])
        missing.run()
        self.assertEqual(missing.state, "unavailable: /nonexistent/ss not found")
        with mock.patch("subprocess.Popen", side_effect=OSError("no fork")):
            broken = SocketEventMonitor(command=[sys.executable])
            broken.run()
        self.assertEqual(broken.state, "unavailable: no fork")
        ended = SocketEventMonitor(command=[sys.executable, "-c", "raise SystemExit(3)"])
        ended.run()
        self.assertEqual(ended.state, "stopped (exit 3)")

    def test_stop_ends_a_live_stream(self):
        m = SocketEventMonitor(command=sleeper("tcp UNCONN 0 1 10.0.0.2:40000 1.1.1.1:443"))
        m.start()
        self.assertTrue(wait_for(lambda: m.received == 1))
        m.stop()
        m.join(5)
        self.assertFalse(m.is_alive())
        self.assertIsNotNone(m._proc.poll())
        self.assertEqual(m.state, "live")
        SocketEventMonitor().stop()


class TestHeadlessMonitors(unittest.TestCase):
    """The CLI with both monitors on (the rest of the suite turns them off)."""

    def test_summary_reports_both_and_they_are_stopped(self):
        import blackice_traffic as bit
        from blackice.cli import headless
        made = []

        def dns_factory(cache):
            made.append(DnsMonitor(cache, command=sleeper(DNS_LINES[1])))
            return made[-1]

        def events_factory():
            made.append(SocketEventMonitor(
                command=sleeper("tcp UNCONN 0 1 10.0.0.2:40000 93.184.216.34:443")))
            return made[-1]

        tmp = tempfile.mkdtemp(prefix="blackice-headless-mon-")
        self.addCleanup(shutil.rmtree, tmp, True)
        path = os.path.join(tmp, "watchlist.txt")
        open(path, "w").close()
        args = bit.build_arg_parser().parse_args(
            ["--duration", "1.5", "--interval", "0.5", "--watchlist", path])
        out = io.StringIO()
        env = {k: v for k, v in os.environ.items() if k != "BLACKICE_NO_MONITORS"}
        with mock.patch.dict(os.environ, env, clear=True), \
             mock.patch.object(headless, "DnsMonitor", side_effect=dns_factory), \
             mock.patch.object(headless, "SocketEventMonitor", side_effect=events_factory), \
             mock.patch("psutil.net_connections", return_value=[]), \
             mock.patch.object(bit.ProcTrafficSampler, "available", return_value=False), \
             mock.patch("sys.stdout", new=out), mock.patch("sys.stderr", new=io.StringIO()):
            rc = bit.run_headless(args)
        text = out.getvalue()
        self.assertEqual(rc, bit.EXIT_OK, text)
        self.assertIn("events    : 1 socket close(s) seen between scans (live)", text)
        self.assertIn("dns names : live, 1 learned", text)
        self.assertIn("contacts  : 1", text)   # the close event became a contact
        for monitor in made:
            monitor.join(5)
            self.assertFalse(monitor.is_alive())
            self.assertIsNotNone(monitor._proc.poll())


class TestThreadBridge(unittest.TestCase):
    def test_carries_calls_from_a_plain_thread(self):
        import threading
        from blackice.ui.workers import ThreadBridge
        bridge = ThreadBridge()
        got = []
        bridge.pair.connect(lambda a, b: got.append((a, b)))
        bridge.text.connect(got.append)
        worker = threading.Thread(target=lambda: (bridge.emit_pair("1.1.1.1", "one.example"),
                                                  bridge.emit_text("live")))
        worker.start()
        worker.join()
        self.assertTrue(wait_for(lambda: (_app.processEvents(), len(got) == 2)[1]))
        self.assertEqual(got, [("1.1.1.1", "one.example"), "live"])

    def test_a_deleted_bridge_swallows_late_calls(self):
        from PyQt6 import sip
        from blackice.ui.workers import ThreadBridge
        bridge = ThreadBridge()
        sip.delete(bridge)
        bridge.emit_pair("a", "b")   # the monitor thread outlived the window
        bridge.emit_text("stopped")


class TestMainWindowDnsState(TempDir):
    def test_status_and_log_follow_the_monitor(self):
        w = self.window()
        w.dns_bridge.emit_text("unavailable: the resolved monitor needs root")
        _app.processEvents()
        self.assertIn("DNS NAMES: OFF", w.dash.sub.text())
        self.assertIn("needs root — the Host column shows PTR names only", w.dash.log.toPlainText())
        w.dns_bridge.emit_text("live")
        w.dns_bridge.emit_pair("93.184.216.34", "updates.example.com")
        _app.processEvents()
        self.assertIn("DNS NAMES: resolved", w.dash.sub.text())
        self.assertIn("DNS names online", w.dash.log.toPlainText())


if __name__ == "__main__":
    unittest.main()
