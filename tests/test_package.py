"""The package split, schema migrations, the store writer thread, local
blocklists, the process tree, the history timeline and the map replay."""
import os
import shutil
import sqlite3
import subprocess
import sys
import tempfile
import time
import unittest
import uuid
from unittest import mock

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ.setdefault("BLACKICE_NO_MONITORS", "1")  # no resolvectl/ss -E per test window
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from PyQt6 import QtCore, QtWidgets  # noqa: E402

from blackice.core import timeline
from blackice.core.sensors import geo  # noqa: E402
from blackice.core.sensors.proctree import UNATTRIBUTED_NAME, ancestry, build_process_tree, walk  # noqa: E402
from blackice.core.rules import Blocklist, RuleSet, _BLOCKLIST_CACHE  # noqa: E402
from blackice.core.sensors.scanner import SocketScanner  # noqa: E402
from blackice.core.store import SessionStore  # noqa: E402
from blackice.ui.history_tab import HistoryTab  # noqa: E402
from blackice.ui.map_tab import MapTab  # noqa: E402
from blackice.ui.proctree_tab import ProcessTreeTab  # noqa: E402
from blackice.ui.workers import StoreWriter  # noqa: E402

_app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([sys.argv[0]])


class TempDir(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="blackice-pkg-")

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def path(self, name):
        return os.path.join(self.tmp, name)


# ---------------------------------------------------------------- package

class TestCoreHasNoQt(unittest.TestCase):
    def test_core_and_cli_import_without_pyqt6(self):
        """The point of the split: headless, --watch and the core tests must
        not need a display server or PyQt6 at all."""
        script = (
            "import sys\n"
            "class Block:\n"
            "    def find_spec(self, name, path=None, target=None):\n"
            "        if name.split('.')[0] == 'PyQt6': raise ImportError('blocked')\n"
            "sys.meta_path.insert(0, Block())\n"
            f"sys.path.insert(0, {ROOT!r})\n"
            "import blackice.core.sensors.scanner, blackice.core.store, blackice.core.rules\n"
            "import blackice.core.sensors.proctree, blackice.core.timeline, blackice.core.aggregate\n"
            "import blackice.cli.headless, blackice.cli.selftest, blackice.cli.main\n"
            "assert not any(m.startswith('PyQt6') for m in sys.modules)\n"
            "print('ok')\n")
        out = subprocess.run([sys.executable, "-c", script], capture_output=True,
                             text=True, timeout=60)
        self.assertEqual(out.stdout.strip(), "ok", out.stderr)

    def test_headless_runs_without_pyqt6(self):
        script = (
            "import sys, runpy\n"
            "class Block:\n"
            "    def find_spec(self, name, path=None, target=None):\n"
            "        if name.split('.')[0] == 'PyQt6': raise ImportError('blocked')\n"
            "sys.meta_path.insert(0, Block())\n"
            f"sys.argv = [{os.path.join(ROOT, 'blackice_traffic.py')!r}, '--headless',"
            " '--duration', '0', '--watchlist', '/dev/null']\n"
            f"runpy.run_path({os.path.join(ROOT, 'blackice_traffic.py')!r}, run_name='__main__')\n")
        out = subprocess.run([sys.executable, "-c", script], capture_output=True,
                             text=True, timeout=60)
        self.assertEqual(out.returncode, 0, out.stderr)
        self.assertIn("headless", out.stdout)

    def test_the_compat_module_still_exposes_the_old_names(self):
        import blackice_traffic as bit
        for name in ("ConnScanner", "SessionStore", "RuleSet", "MainWindow", "run_headless",
                     "ProcessTreeTab", "build_process_tree", "replay_frame", "StoreWriter"):
            self.assertTrue(hasattr(bit, name), name)


class TestGeoCache(unittest.TestCase):
    def test_lookups_are_memoised_and_a_new_reader_is_used_at_once(self):
        cache = geo.GeoCache()
        reader = mock.Mock()
        reader.city.return_value = mock.Mock(
            country=mock.Mock(iso_code="DE"), city=mock.Mock(name="x"), subdivisions=[],
            location=mock.Mock(latitude=1.0, longitude=2.0))
        reader.city.return_value.city.name = "Berlin"
        with mock.patch.object(geo, "HAVE_GEOIP", True), mock.patch.object(geo, "_geoip_reader", None):
            self.assertEqual(cache.geo("8.8.8.8")[2], "GeoIP unavailable")
            with mock.patch.object(geo, "_geoip_reader", reader):
                self.assertEqual(cache.geo("8.8.8.8")[3], "DE")
                cache.geo("8.8.8.8")
                self.assertEqual(reader.city.call_count, 1)

    def test_capacity_is_bounded(self):
        cache = geo.GeoCache(capacity=3)
        for i in range(10):
            cache.geo(f"10.0.0.{i}")
        self.assertEqual(len(cache._geo), 3)


# ---------------------------------------------------------------- schema

class TestMigrations(TempDir):
    def test_a_fresh_database_is_created_at_the_current_version(self):
        store = SessionStore(self.path("h.db"))
        self.assertTrue(store.open())
        db = store._db
        self.assertEqual(SessionStore.schema_version(db), SessionStore.SCHEMA_VERSION)
        self.assertIn("rx_bytes", SessionStore._columns(db, "contacts"))
        self.assertIn("ended", SessionStore._columns(db, "sessions"))
        store.close()

    def test_a_0_12_database_without_ended_is_walked_forward(self):
        db = sqlite3.connect(self.path("h.db"))
        db.execute("CREATE TABLE sessions (started REAL PRIMARY KEY, version TEXT)")
        db.execute("INSERT INTO sessions VALUES (1.0, '0.12')")
        db.commit()
        db.close()
        store = SessionStore(self.path("h.db"))
        self.assertTrue(store.open(), store.error)
        self.assertEqual(store.sessions_summary()["sessions"], 2)
        store.close()

    def test_each_step_runs_once(self):
        store = SessionStore(self.path("h.db"))
        store.open()
        store.close()
        with mock.patch.object(SessionStore, "_MIGRATIONS", {}) as steps:
            store = SessionStore(self.path("h.db"))
            self.assertTrue(store.open())  # nothing to run, nothing looked up
            store.close()
        self.assertEqual(steps, {})

    def test_a_database_from_a_newer_release_is_left_alone(self):
        db = sqlite3.connect(self.path("h.db"))
        db.execute(f"PRAGMA user_version = {SessionStore.SCHEMA_VERSION + 1}")
        db.commit()
        db.close()
        store = SessionStore(self.path("h.db"))
        self.assertFalse(store.open())
        self.assertIn("newer than this release", store.error)
        self.assertFalse(store.enabled)

    def test_a_failed_step_rolls_back_and_keeps_the_old_version(self):
        db = sqlite3.connect(self.path("h.db"))
        SessionStore._to_v1(db)
        db.execute("PRAGMA user_version = 1")
        db.commit()
        db.close()

        def boom(_db):
            _db.execute("CREATE TABLE half_done (x)")
            raise sqlite3.OperationalError("disk on fire")
        steps = {**SessionStore._MIGRATIONS, 2: boom}
        with mock.patch.object(SessionStore, "_MIGRATIONS", steps):
            store = SessionStore(self.path("h.db"))
            self.assertFalse(store.open())
        db = sqlite3.connect(self.path("h.db"))
        self.assertEqual(SessionStore.schema_version(db), 1)
        tables = {r[0] for r in db.execute("SELECT name FROM sqlite_master WHERE type='table'")}
        self.assertNotIn("half_done", tables)
        db.close()


class TestStoreWrites(TempDir):
    def setUp(self):
        super().setUp()
        self.store = SessionStore(self.path("h.db"))
        self.store.open()

    def tearDown(self):
        self.store.close()
        super().tearDown()

    def life(self, cid="a", lifecycle="ongoing", last=100.0, **kw):
        row = dict(connection_id=cid, lifecycle=lifecycle, first_seen=50.0, last_seen=last,
                   closed_at=None, proto="tcp", ip="8.8.8.8", port=443)
        row.update(kw)
        return row

    def stored_last_seen(self, cid="a"):
        return self.store._db.execute(
            "SELECT last_seen FROM connection_history WHERE connection_id=?", (cid,)).fetchone()[0]

    def test_an_open_socket_is_rewritten_at_most_once_a_minute(self):
        self.store.record_lifecycles([self.life(lifecycle="opened", last=100.0)], now=100.0)
        self.store.record_lifecycles([self.life(last=103.0)], now=103.0)
        self.assertEqual(self.stored_last_seen(), 100.0)
        self.store.record_lifecycles([self.life(last=170.0)], now=170.0)
        self.assertEqual(self.stored_last_seen(), 170.0)

    def test_a_close_is_written_immediately(self):
        self.store.record_lifecycles([self.life(lifecycle="opened")], now=100.0)
        self.store.record_lifecycles([self.life(lifecycle="closed", last=101.0, closed_at=104.0)], now=104.0)
        self.assertEqual(self.store.recent_lifecycles()[0]["closed_at"], 104.0)

    def test_bytes_accumulate_on_the_contact(self):
        self.store.record_contacts([{"ip": "8.8.8.8", "port": 443, "proto": "tcp", "ts": 1.0}])
        self.store.record_bytes({"tcp:8.8.8.8:443": (100, 7)})
        self.store.record_bytes({"tcp:8.8.8.8:443": (50, 0), "tcp:[bad": (1, 1)})
        row = self.store.recent()[0]
        self.assertEqual((row["rx_bytes"], row["tx_bytes"]), (150, 7))

    def test_queries_for_the_timeline(self):
        self.store.record_lifecycles([self.life("a", "opened", first_seen=10.0, last=20.0),
                                      self.life("b", "opened", first_seen=500.0, last=600.0)], now=0)
        self.store.record_sample(15.0, 1.0, 2.0)
        self.assertEqual([r["connection_id"] for r in self.store.lifecycles_between(0, 100)], ["a"])
        self.assertEqual(self.store.samples_between(0, 100), [(15.0, 1.0, 2.0)])
        lo, hi = self.store.span()
        self.assertLessEqual(lo, 20.0)


class TestStoreWriter(TempDir):
    def test_writes_land_in_order_on_the_thread(self):
        store = SessionStore(self.path("h.db"))
        store.open()
        writer = StoreWriter(store)
        writer.start()
        for i in range(20):
            writer.submit("record_contacts", [{"ip": f"203.0.113.{i}", "port": 443,
                                               "proto": "tcp", "ts": float(i)}])
        self.assertTrue(writer.drain())
        self.assertEqual(store.counts()[0], 20)
        writer.stop()
        self.assertTrue(writer.wait(3000))
        store.close()

    def test_not_started_means_synchronous(self):
        store = SessionStore(self.path("h.db"))
        store.open()
        StoreWriter(store).submit("record_sample", 1.0, 2.0, 3.0)
        self.assertEqual(store.counts()[1], 1)
        store.close()

    def test_only_writes_are_accepted(self):
        with self.assertRaises(ValueError):
            StoreWriter(SessionStore(self.path("h.db"))).submit("clear")

    def test_a_closed_store_drops_writes_quietly(self):
        writer = StoreWriter(SessionStore(self.path("h.db")))
        writer.submit("record_sample", 1.0, 2.0, 3.0)  # not open: no file created
        self.assertFalse(os.path.exists(self.path("h.db")))


# ---------------------------------------------------------------- blocklists

class TestBlocklists(TempDir):
    def setUp(self):
        super().setUp()
        _BLOCKLIST_CACHE.clear()

    def write(self, name, text):
        with open(self.path(name), "w") as f:
            f.write(text)
        return self.path(name)

    def test_netset_format(self):
        bl = Blocklist.from_lines("x", [
            "# FireHOL style", "; Spamhaus style", "", "198.51.100.0/24 ; SBL123",
            "203.0.113.7", "2001:db8::/32", "not-an-address", "300.1.1.1"])
        import ipaddress as ia
        self.assertEqual((bl.entries, bl.skipped), (3, 2))
        self.assertTrue(bl.contains(ia.ip_address("198.51.100.200")))
        self.assertTrue(bl.contains(ia.ip_address("203.0.113.7")))
        self.assertFalse(bl.contains(ia.ip_address("203.0.113.8")))
        self.assertTrue(bl.contains(ia.ip_address("2001:db8:1::5")))
        self.assertTrue(bl.contains(ia.ip_address("::ffff:203.0.113.7")))
        self.assertFalse(bl.contains(None))

    def test_include_is_relative_to_the_watchlist(self):
        self.write("bad.netset", "198.51.100.0/24\n")
        self.write("watchlist.txt", "include bad.netset BADNET\ninclude other.txt\n")
        self.write("other.txt", "192.0.2.1\n")
        rules = RuleSet.load(self.path("watchlist.txt"))
        self.assertEqual(rules.errors, [])
        self.assertEqual(rules.match({"ip": "198.51.100.9"}), ["BADNET"])
        self.assertEqual(rules.match({"ip": "192.0.2.1"}), ["LIST other.txt"])
        self.assertEqual(rules.match({"ip": "8.8.8.8"}), [])
        self.assertEqual(rules.list_entries, 2)
        self.assertIn("+ 2 listed network(s) from 2 file(s)", rules.summary())

    def test_a_missing_list_is_an_error_like_a_bad_rule(self):
        rules = RuleSet.parse("include nowhere.netset\n", base_dir=self.tmp)
        self.assertEqual(len(rules.errors), 1)
        self.assertIn("line 1: include nowhere.netset", rules.errors[0])

    def test_junk_lines_are_a_note_not_an_error(self):
        self.write("l.txt", "1.2.3.4\nhello\n")
        rules = RuleSet.parse("include l.txt\n", base_dir=self.tmp)
        self.assertEqual(rules.errors, [])
        self.assertIn("1 unparseable line(s) skipped", rules.notes[0])

    def test_reparsing_reuses_an_unchanged_file_and_rereads_a_changed_one(self):
        path = self.write("l.txt", "1.2.3.4\n")
        first = RuleSet.parse("include l.txt\n", base_dir=self.tmp)._lists[0]
        self.assertIs(RuleSet.parse("include l.txt\n", base_dir=self.tmp)._lists[0], first)
        self.write("l.txt", "1.2.3.4\n5.6.7.8\n")
        os.utime(path, ns=(time.time_ns() + 10**9, time.time_ns() + 10**9))
        self.assertEqual(RuleSet.parse("include l.txt\n", base_dir=self.tmp).list_entries, 2)

    def test_a_large_list_matches_quickly(self):
        lines = [f"10.{i // 256}.{i % 256}.0/24" for i in range(65536)]
        bl = Blocklist.from_lines("big", lines)
        import ipaddress as ia
        start = time.perf_counter()
        for i in range(2000):
            bl.contains(ia.ip_address(f"10.{i % 256}.{i % 200}.1"))
        self.assertLess(time.perf_counter() - start, 0.5)


# ---------------------------------------------------------------- process tree

def proc(pid, ppid, name, **kw):
    info = {"pid": pid, "ppid": ppid, "name": name, "user": "u", "executable": f"/bin/{name}",
            "cmdline": name, "started": 1.0, "exe_flags": []}
    info.update(kw)
    return info


class TestProcessTree(unittest.TestCase):
    TABLE = {1: proc(1, 0, "systemd"), 100: proc(100, 1, "sshd"),
             200: proc(200, 100, "bash"), 300: proc(300, 200, "curl", exe_flags=["EXE IN /tmp"])}

    def test_sockets_hang_under_their_owner_and_counts_roll_up(self):
        sockets = [{"pid": 300, "ip": "8.8.8.8", "port": 443, "lifecycle": "ongoing"},
                   {"pid": 300, "ip": "1.1.1.1", "port": 443, "lifecycle": "closed"},
                   {"pid": 0, "ip": "9.9.9.9", "port": 53, "lifecycle": "ongoing"}]
        roots = build_process_tree(self.TABLE, sockets, [{"pid": 100, "port": 22, "proto": "tcp"}])
        names = [n["name"] for _d, n in walk(roots)]
        self.assertEqual(names, ["systemd", "sshd", "bash", "curl", UNATTRIBUTED_NAME])
        systemd = roots[0]
        self.assertEqual((systemd["total_sockets"], systemd["total_listeners"]), (1, 1))
        self.assertEqual(roots[-1]["total_sockets"], 1)

    def test_init_is_not_adopted_by_the_unattributed_bucket(self):
        roots = build_process_tree(self.TABLE, [{"pid": 0, "ip": "9.9.9.9", "port": 53}])
        roots = build_process_tree(self.TABLE, [{"pid": 300, "ip": "8.8.8.8", "port": 1},
                                                {"pid": 0, "ip": "9.9.9.9", "port": 53}])
        self.assertEqual({r["name"] for r in roots}, {"systemd", UNATTRIBUTED_NAME})

    def test_an_owner_missing_from_the_table_is_not_dropped(self):
        roots = build_process_tree({}, [{"pid": 4242, "ip": "8.8.8.8", "port": 443}])
        self.assertEqual(roots[0]["name"], UNATTRIBUTED_NAME)

    def test_ancestry(self):
        self.assertEqual([p["name"] for p in ancestry(self.TABLE, 300)],
                         ["curl", "bash", "sshd", "systemd"])

    def test_the_scanner_walks_up_to_init(self):
        scanner = SocketScanner()
        table = scanner._build_process_table([os.getpid()])
        self.assertIn(os.getpid(), table)
        self.assertIn(os.getppid(), table)
        self.assertEqual(table[os.getpid()]["ppid"], os.getppid())


class TestProcessTreeTab(unittest.TestCase):
    def tab(self):
        tab = ProcessTreeTab()
        tab.set_processes(TestProcessTree.TABLE)
        tab.set_sockets([{"pid": 300, "ip": "8.8.8.8", "port": 443, "proto": "tcp",
                          "state": "ESTABLISHED", "connection_id": "c1", "exe_flags": ["EXE IN /tmp"]},
                         {"pid": 100, "ip": "203.0.113.5", "port": 22, "proto": "tcp",
                          "connection_id": "c2", "country": "RU"}])
        tab.rebuild()
        return tab

    def test_tree_and_flags(self):
        tab = self.tab()
        curl = tab.find_item("curl")
        self.assertIsNotNone(curl)
        self.assertIn("✗EXE IN /tmp", curl.text(tab.C_FLAGS))
        self.assertEqual(curl.parent().text(tab.C_NAME), "bash")
        tab.set_rules(RuleSet.parse("country RU RUSSIA\n"))
        tab.rebuild()
        self.assertIn("⚑RUSSIA", tab.find_item("sshd").child(1).text(tab.C_FLAGS)
                      + tab.find_item("sshd").child(0).text(tab.C_FLAGS))
        tab.deleteLater()

    def test_filters(self):
        tab = self.tab()
        tab.filter.setText("curl")
        tab.rebuild()
        self.assertIsNotNone(tab.find_item("curl"))
        self.assertIsNotNone(tab.find_item("systemd"))  # ancestors stay for context
        self.assertEqual(tab.find_item("sshd").childCount(), 1)  # only bash → curl
        tab.filter.setText("")
        tab.flagged_only.setChecked(True)
        tab.rebuild()
        self.assertIsNotNone(tab.find_item("curl"))
        tab.deleteLater()

    def test_collapsed_choice_survives_a_rebuild(self):
        tab = self.tab()
        bash = tab.find_item("bash")
        bash.setExpanded(False)
        tab.rebuild()
        self.assertFalse(tab.find_item("bash").isExpanded())
        self.assertTrue(tab.find_item("sshd").isExpanded())
        tab.deleteLater()

    def test_not_rebuilt_while_hidden_or_frozen(self):
        tab = ProcessTreeTab()
        tab.set_processes(TestProcessTree.TABLE)
        tab.set_sockets([{"pid": 300, "ip": "8.8.8.8", "port": 443, "connection_id": "x"}])
        self.assertEqual(tab.item_count(), 0)  # never shown
        self.assertTrue(tab._dirty)
        tab.deleteLater()


# ---------------------------------------------------------------- timeline

def life(t0, t1, closed=True, **kw):
    row = {"connection_id": uuid.uuid4().hex, "proto": "tcp", "ip": "8.8.8.8", "port": 443,
           "process": "firefox", "first_seen": t0, "last_seen": t1,
           "closed_at": t1 if closed else None, "lat": 52.5, "lon": 13.4}
    row.update(kw)
    return row


class TestTimelineData(unittest.TestCase):
    def test_lifetime_never_invents_a_close(self):
        self.assertEqual(timeline.lifetime(life(10, 20)), (10.0, 20.0))
        self.assertEqual(timeline.lifetime(life(10, 30, closed=False)), (10.0, 30.0))

    def test_lanes_clip_sort_and_fold(self):
        rows = [life(0, 10, process="a"), life(5, 50, process="b"), life(6, 7, process="b"),
                life(200, 300, process="c")]
        lanes = timeline.build_lanes(rows, 4, 100)
        self.assertEqual([l["label"] for l in lanes], ["b", "a"])
        self.assertEqual(lanes[1]["bars"][0][:2], (4, 10))
        many = [life(0, 1, process=f"p{i}") for i in range(10)]
        folded = timeline.build_lanes(many, 0, 10, max_lanes=4)
        self.assertEqual(len(folded), 4)
        self.assertEqual(folded[-1]["label"], "(7 more)")
        self.assertEqual(sum(l["count"] for l in folded), 10)

    def test_lanes_by_binary_and_network(self):
        rows = [life(0, 1, executable="/usr/bin/x", asn="AS1 X")]
        self.assertEqual(timeline.build_lanes(rows, 0, 2, by="executable")[0]["label"], "/usr/bin/x")
        self.assertEqual(timeline.build_lanes(rows, 0, 2, by="asn")[0]["label"], "AS1 X")

    def test_replay_frame(self):
        rows = [life(0, 100), life(0, 100, ip="1.1.1.1"), life(150, 160, ip="9.9.9.9"),
                life(0, 100, lat=0.0, lon=0.0, ip="7.7.7.7")]
        frame = timeline.replay_frame(rows, 50)
        self.assertEqual({p["ip"] for p in frame}, {"8.8.8.8", "1.1.1.1"})
        self.assertTrue(all(p["fade"] == 0.0 for p in frame))
        later = timeline.replay_frame(rows, 110, trail=20)
        self.assertTrue(all(0.0 < p["fade"] <= 0.5 for p in later))
        self.assertEqual(timeline.replay_frame(rows, 130, trail=20), [])
        twice = timeline.replay_frame([life(0, 100), life(10, 90)], 50)
        self.assertEqual(twice[0]["lifetimes"], 2)

    def test_density_and_ticks(self):
        rows = [life(0, 10), life(20, 30), life(500, 600, ip="1.1.1.1")]
        dens = timeline.density(rows, 0, 100)
        self.assertEqual([(p["ip"], p["lifetimes"]) for p in dens], [("8.8.8.8", 2)])
        ticks = timeline.nice_ticks(0, 3600)
        self.assertTrue(2 <= len(ticks) <= 9)
        self.assertTrue(all(t % 300 == 0 for t in ticks))


class TestTimelineAndReplayUi(TempDir):
    def setUp(self):
        super().setUp()
        self.store = SessionStore(self.path("h.db"))
        self.store.open()
        now = time.time()
        rows = [dict(life(now - 3000 + i * 60, now - 2900 + i * 60, process=p),
                     ip=f"203.0.113.{i}", lifecycle="closed")
                for i, p in enumerate(["firefox", "curl", "firefox"] * 5)]
        self.store.record_lifecycles(rows, now=now)
        self.store.record_sample(now - 1000, 10.0, 5.0)

    def tearDown(self):
        self.store.close()
        super().tearDown()

    def test_history_tab_timeline(self):
        tab = HistoryTab(self.store)
        tab.view_combo.setCurrentText("TIMELINE")
        self.assertEqual(tab.pages.currentIndex(), 1)
        self.assertEqual([l["label"] for l in tab.timeline.lanes], ["firefox", "curl"])
        self.assertIn("15 socket lifetimes in 2 lane(s)", tab.summary.text())
        tab.filter_edit.setText("curl")
        self.assertEqual([l["label"] for l in tab.timeline.lanes], ["curl"])
        tab.timeline.resize(900, 300)
        tab.timeline.grab()  # paints without raising
        tab.view_combo.setCurrentText("TABLE")
        self.assertEqual(tab.pages.currentIndex(), 0)
        tab.deleteLater()

    def test_timeline_zoom_is_clamped_to_the_window(self):
        tab = HistoryTab(self.store)
        tab.view_combo.setCurrentText("TIMELINE")
        tl = tab.timeline
        tl.set_view(tl.start - 9999, tl.start + 10)
        self.assertGreaterEqual(tl.v0, tl.start)
        self.assertGreaterEqual(tl.v1 - tl.v0, 30.0)
        tab.deleteLater()

    def test_map_replay_holds_live_points_and_restores_them(self):
        tab = MapTab()
        live = {"proto": "tcp", "ip": "8.8.4.4", "port": 53, "lat": 1.0, "lon": 1.0}
        tab.push_points([live])
        self.assertEqual(tab.world.point_count(), 1)
        tab.set_store(self.store)
        tab.replay_enable.setChecked(True)
        tab.replay_slider.setValue(tab.SLIDER_STEPS)
        self.assertTrue(tab.world.replay_caption.startswith("REPLAY"))
        tab.replay_heat.setChecked(True)
        self.assertEqual(tab.world.point_count(), 15)
        tab.push_points([dict(live, ip="9.9.9.9")])  # arrives during replay
        self.assertEqual(tab.world.point_count(), 15)
        tab.replay_enable.setChecked(False)
        self.assertEqual({p["ip"] for p in tab.world.snapshot_points()}, {"8.8.4.4", "9.9.9.9"})
        self.assertEqual(tab.world.replay_caption, "")
        tab.deleteLater()

    def test_replay_needs_history(self):
        tab = MapTab()
        tab.set_store(None)
        self.assertFalse(tab.replay_enable.isEnabled())
        tab.set_replay(True)
        self.assertFalse(tab.replaying())
        tab.deleteLater()

    def test_playback_advances_and_stops_at_the_end(self):
        tab = MapTab()
        tab.set_store(self.store)
        tab.replay_enable.setChecked(True)
        tab.replay_slider.setValue(tab.SLIDER_STEPS - 1)
        tab._toggle_play()
        self.assertTrue(tab._replay_timer.isActive())
        tab._replay_tick()
        self.assertEqual(tab.replay_slider.value(), tab.SLIDER_STEPS)
        self.assertFalse(tab._replay_timer.isActive())
        tab.deleteLater()


def tearDownModule():
    # Widgets released with deleteLater() are only destroyed by a running
    # event loop, and a QWebEnginePage (MAP tab) that outlives its profile
    # crashes the interpreter at exit, failing the run after "OK".
    _app.processEvents()
    _app.sendPostedEvents(None, QtCore.QEvent.Type.DeferredDelete)


if __name__ == "__main__":
    unittest.main()
