"""Per-process habits (attributed per program, keyed on the binary as well as
the name) and executable integrity flags."""
import io
import os
import shutil
import sqlite3
import sys
import tempfile
import time
import unittest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ.setdefault("BLACKICE_NO_MONITORS", "1")  # no resolvectl/ss -E per test window
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from PyQt6 import QtWidgets  # noqa: E402
import blackice_traffic as bit  # noqa: E402

_app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

NEVER = lambda _p: False  # noqa: E731
ALWAYS = lambda _p: True  # noqa: E731


def contact(**kw):
    row = {"ip": "8.8.8.8", "port": 443, "proto": "tcp", "ts": time.time(),
           "process": "firefox", "executable": "/usr/lib/firefox/firefox",
           "asn": "AS15169 GOOGLE", "country": "US"}
    row.update(kw)
    return row


class TestExecutableFlags(unittest.TestCase):
    def test_ordinary_and_unknown_binaries_are_clean(self):
        self.assertEqual(bit.executable_flags("/usr/bin/curl"), [])
        self.assertEqual(bit.executable_flags(""), [])
        self.assertEqual(bit.executable_flags(None), [])

    def test_memfd_is_fileless_execution(self):
        self.assertEqual(bit.executable_flags("/memfd:x (deleted)"), [bit.EXE_FLAG_MEMFD])

    def test_a_binary_gone_from_disk_is_flagged(self):
        self.assertEqual(bit.executable_flags("/opt/agent (deleted)", exists=NEVER),
                         [bit.EXE_FLAG_DELETED])

    def test_a_binary_replaced_by_an_upgrade_is_not(self):
        self.assertEqual(bit.executable_flags("/usr/bin/firefox (deleted)", exists=ALWAYS), [])

    def test_scratch_directories(self):
        for root in ("/tmp", "/var/tmp", "/dev/shm", "/run/shm"):
            self.assertEqual(bit.executable_flags(f"{root}/x", ismount=NEVER),
                             [f"EXE IN {root}"])
        # A prefix, not a directory: /tmpfiles is not /tmp.
        self.assertEqual(bit.executable_flags("/tmpfiles/x", ismount=NEVER), [])

    def test_deleted_and_scratch_together(self):
        self.assertEqual(bit.executable_flags("/dev/shm/x (deleted)", exists=NEVER,
                                              ismount=NEVER),
                         [bit.EXE_FLAG_DELETED, "EXE IN /dev/shm"])

    def test_appimage_only_when_it_really_is_a_mount(self):
        path = "/tmp/.mount_ObsidXyZ/obsidian"
        self.assertEqual(bit.executable_flags(path, ismount=ALWAYS), [])
        self.assertEqual(bit.executable_flags(path, ismount=NEVER), ["EXE IN /tmp"])

    def test_read_exe_link(self):
        self.assertTrue(bit.read_exe_link(os.getpid()))
        self.assertEqual(bit.read_exe_link(0), "")
        self.assertEqual(bit.read_exe_link(2 ** 22 + 12345), "")

    def test_the_scanner_carries_the_flags(self):
        point = bit.ConnPoint(ip="1.1.1.1", port=80, proto="tcp", lat=0, lon=0,
                              label="", ts=0)
        self.assertEqual(point.exe_flags, [])
        scanner = bit.ConnScanner()
        scanner._exe_flag_cache = {}
        self.assertEqual(scanner._exe_flags(0), [])
        scanner._exe_flag_cache[42] = ["EXE IN /tmp"]
        flags = scanner._exe_flags(42)
        flags.append("mutated")
        self.assertEqual(scanner._exe_flags(42), ["EXE IN /tmp"])


class TestNormalizeExecutable(unittest.TestCase):
    def test_volatile_segments(self):
        n = bit.normalize_executable
        self.assertEqual(n("/snap/firefox/4793/usr/lib/firefox/firefox"),
                         n("/snap/firefox/5014/usr/lib/firefox/firefox"))
        self.assertEqual(n("/nix/store/" + "a" * 32 + "-curl-8/bin/curl"),
                         n("/nix/store/" + "b" * 32 + "-curl-8/bin/curl"))
        self.assertEqual(n("/tmp/.mount_AppAbc/app"), n("/tmp/.mount_AppXyz/app"))
        self.assertEqual(n("/usr/bin/x (deleted)"), "/usr/bin/x")
        self.assertEqual(n(None), "")
        self.assertNotEqual(n("/usr/bin/sshd"), n("/tmp/sshd"))


class TestProcessHabits(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="blackice-habits-")
        self.path = os.path.join(self.tmp, "history.db")

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_a_shared_endpoint_counts_for_every_program(self):
        """The bug: contacts is keyed on the endpoint, so the second program
        to reach it overwrote the first one's habit."""
        store = bit.SessionStore(self.path)
        store.open()
        store.record_contacts([contact()])
        store.record_contacts([contact(process="curl", executable="/usr/bin/curl")])
        profiles = store.process_profiles()
        store.close()
        self.assertIn("AS15169", profiles["firefox"]["asn"])
        self.assertIn("AS15169", profiles["curl"]["asn"])
        self.assertEqual(profiles["firefox"]["exe"], {"/usr/lib/firefox/firefox"})

    def test_hits_accumulate_per_program(self):
        store = bit.SessionStore(self.path)
        store.open()
        for _ in range(3):
            store.record_contacts([contact()])
        store.record_contacts([contact(process="curl", executable="/usr/bin/curl")])
        profiles = store.process_profiles()
        store.close()
        self.assertEqual(profiles["firefox"]["hits"], 3)
        self.assertEqual(profiles["curl"]["hits"], 1)

    def _legacy_db(self):
        """A database as 0.16.0 wrote it: no process_habits, user_version 0."""
        db = sqlite3.connect(self.path)
        for stmt in bit.SessionStore.SCHEMA:
            if "process_habits" not in stmt:
                db.execute(stmt)
        now = time.time()
        db.executemany(
            "INSERT INTO contacts(ip, port, proto, first_seen, last_seen, hits,"
            " country, asn, process) VALUES (?,?,?,?,?,?,?,?,?)",
            [("8.8.8.8", 443, "tcp", now - 100, now, 15, "us", "AS15169 GOOGLE", "firefox"),
             ("8.8.4.4", 443, "tcp", now - 50, now, 10, "US", "AS15169 GOOGLE", "firefox"),
             ("1.1.1.1", 443, "tcp", now - 50, now, 4, "AU", "AS13335 CF", "curl"),
             ("9.9.9.9", 53, "udp", now, now, 2, "CH", "AS19281 Q9", "")])
        db.commit()
        db.close()

    def test_upgrading_keeps_what_the_baseline_learned(self):
        self._legacy_db()
        store = bit.SessionStore(self.path)
        self.assertTrue(store.open())
        profiles = store.process_profiles()
        version = store._db.execute("PRAGMA user_version").fetchone()[0]
        store.close()
        self.assertEqual(version, bit.SessionStore.SCHEMA_VERSION)
        self.assertEqual(profiles["firefox"]["hits"], 25)
        self.assertEqual(profiles["firefox"]["asn"], {"AS15169"})
        self.assertEqual(profiles["firefox"]["country"], {"US"})
        self.assertEqual(profiles["firefox"]["exe"], set())
        self.assertEqual(set(profiles), {"firefox", "curl"})

    def test_the_backfill_runs_once(self):
        self._legacy_db()
        for _ in range(3):
            store = bit.SessionStore(self.path)
            store.open()
            hits = store.process_profiles()["firefox"]["hits"]
            store.close()
        self.assertEqual(hits, 25)

    def test_forget_all_and_retention_cover_habits(self):
        store = bit.SessionStore(self.path)
        store.open()
        store.record_contacts([contact(ts=time.time() - 40 * 86400)])
        store.record_contacts([contact(process="curl", executable="/usr/bin/curl")])
        store.purge()
        self.assertEqual(set(store.process_profiles()), {"curl"})
        store.clear()
        self.assertEqual(store.process_profiles(), {})
        store.close()


class TestBinaryBaseline(unittest.TestCase):
    def baseline(self, exe=("/usr/sbin/sshd",)):
        return bit.ProcessBaseline({"sshd": {
            "asn": {"AS15169"}, "country": {"US"}, "exe": set(exe), "hits": 50}})

    def point(self, **kw):
        return contact(**{"process": "sshd", "executable": "/usr/sbin/sshd", **kw})

    def test_a_known_name_from_a_new_binary_is_flagged(self):
        hits = self.baseline().judge(self.point(executable="/tmp/.x/sshd"))
        self.assertEqual(hits, ["/tmp/.x/sshd NEW BINARY FOR sshd"])

    def test_the_usual_binary_is_quiet(self):
        self.assertEqual(self.baseline().judge(self.point()), [])

    def test_no_recorded_binary_means_no_judgement(self):
        # Habits backfilled from an older database carry no path.
        self.assertEqual(self.baseline(exe=()).judge(self.point(executable="/tmp/sshd")), [])

    def test_unknown_binary_is_not_a_finding(self):
        self.assertEqual(self.baseline().judge(self.point(executable="")), [])

    def test_a_snap_refresh_is_not_a_new_binary(self):
        baseline = bit.ProcessBaseline({"firefox": {
            "asn": {"AS15169"}, "country": {"US"}, "hits": 50,
            "exe": {bit.normalize_executable("/snap/firefox/4793/usr/lib/firefox/firefox")}}})
        point = contact(executable="/snap/firefox/5014/usr/lib/firefox/firefox")
        self.assertEqual(baseline.judge(point), [])

    def test_end_to_end_through_the_store(self):
        tmp = tempfile.mkdtemp(prefix="blackice-habits-")
        try:
            store = bit.SessionStore(os.path.join(tmp, "history.db"))
            store.open()
            for _ in range(bit.ProcessBaseline.MIN_OBSERVATIONS):
                store.record_contacts([self.point()])
            baseline = bit.ProcessBaseline(store.process_profiles())
            store.close()
        finally:
            shutil.rmtree(tmp, ignore_errors=True)
        self.assertEqual(baseline.judge(self.point()), [])
        self.assertEqual(baseline.judge(self.point(executable="/dev/shm/sshd")),
                         ["/dev/shm/sshd NEW BINARY FOR sshd"])


class TestIntegrityInTheUi(unittest.TestCase):
    def test_flags_column_colour_and_one_announcement(self):
        tab = bit.ConnectionsTab()
        seen = []
        tab.anomalyNoticed.connect(lambda e, l: seen.append((e, l)))
        p = contact(ip="203.0.113.7", process="bi", exe_flags=["EXE IN /dev/shm"])
        tab.add_points([p])
        tab.add_points([dict(p, ts=time.time() + 30)])
        self.assertIn("✗EXE IN /dev/shm", tab.model.item(0, tab.C_FLAGS).text())
        self.assertEqual(tab.model.item(0, tab.C_IP).foreground().color().name(),
                         bit.AMBER.name())
        self.assertEqual(seen, [("203.0.113.7:443", "EXE IN /dev/shm (bi)")])
        self.assertIn("Binary integrity: EXE IN /dev/shm",
                      tab.model.item(0, tab.C_PROCESS).toolTip())
        tab.deleteLater()


class TestIntegrityHeadless(unittest.TestCase):
    def test_aggregator_flags_are_sticky(self):
        agg = bit.ContactAggregator()
        agg.add([contact(exe_flags=[bit.EXE_FLAG_DELETED])])
        agg.add([contact()])
        self.assertEqual(agg.rows()[0]["flags"], "✗EXE DELETED")

    def test_watch_announces_each_finding_once(self):
        out, seen = io.StringIO(), set()
        rows = [contact(pid=7, exe_flags=[bit.EXE_FLAG_MEMFD])]
        bit._integrity_report(rows, seen, False, out)
        bit._integrity_report(rows, seen, False, out)
        self.assertEqual(out.getvalue().count("[~] INTEGRITY"), 1)
        self.assertIn("pid 7", out.getvalue())


if __name__ == "__main__":
    unittest.main()
