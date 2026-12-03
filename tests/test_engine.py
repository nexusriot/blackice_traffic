"""The Qt-free detection engine, and headless runs that use it: the same
judgement the CONTACTS tab makes, history included.

    QT_QPA_PLATFORM=offscreen python3 -m unittest discover -s tests
"""
import io
import json
import os
import shutil
import sys
import tempfile
import time
import unittest
from unittest import mock

os.environ.setdefault("BLACKICE_NO_MONITORS", "1")
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from blackice.cli import headless  # noqa: E402
from blackice.cli.main import build_arg_parser, main  # noqa: E402
from blackice.core.detect import BeaconDetector, NEW_DESTINATION_FLOOR  # noqa: E402
from blackice.core.engine import DetectionEngine, contact_key  # noqa: E402
from blackice.core.findings import ACKED  # noqa: E402
from blackice.core.model import ConnPoint  # noqa: E402
from blackice.core.rules import RuleSet  # noqa: E402
from blackice.core.store import SessionStore  # noqa: E402

#: public addresses: documentation ranges count as private-ish and are never NEW
PUBLIC = "8.8.8.8"
OTHER = "9.9.9.9"


def _contact(ip=PUBLIC, port=443, ts=None, **kw):
    point = {"ip": ip, "port": port, "proto": "tcp", "lat": 1.0, "lon": 2.0,
             "label": f"{ip}:{port}", "ts": time.time() if ts is None else ts,
             "process": "curl", "asn": "AS64500 Example", "state": "ESTABLISHED",
             "country": "XX", "host": "", "location": "Somewhere XX",
             "lifecycle": "opened", "pid": 4242, "executable": "/usr/bin/curl"}
    point.update(kw)
    return point


class _TempDir(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="blackice-engine-")
        self.addCleanup(shutil.rmtree, self.tmp, True)
        self.db = os.path.join(self.tmp, "history.db")

    def store(self) -> SessionStore:
        return SessionStore(self.db)


class TestEngineWithoutHistory(unittest.TestCase):
    def test_watchlist_hit_is_a_finding_announced_once(self):
        engine = DetectionEngine(RuleSet.parse(f"cidr {PUBLIC}/32 BAD"))
        first = engine.observe([_contact()])
        again = engine.observe([_contact()])
        self.assertEqual([(f["kind"], f["label"], f["severity"], f["fresh"], f["announce"])
                          for f in first], [("watchlist", "BAD", "alert", True, True)])
        self.assertEqual([(f["fresh"], f["announce"]) for f in again], [(False, False)])
        row = engine.findings.rows()[0]
        self.assertEqual(row["count"], 2)

    def test_judges_the_point_in_place(self):
        engine = DetectionEngine(RuleSet.parse("allow process curl"))
        point = _contact()
        engine.observe([point])
        self.assertEqual(point["allow"], ["PROCESS curl"])
        self.assertEqual(point["watch"], [])
        self.assertIs(point["new"], False)      # no history, nothing is NEW
        self.assertIsNone(point["beacon"])

    def test_integrity_is_announced_once_per_process_not_per_socket(self):
        engine = DetectionEngine()
        flags = {"exe_flags": ["EXE IN /tmp"], "executable": "/tmp/x"}
        found = engine.observe([_contact(PUBLIC, **flags), _contact(OTHER, **flags)])
        self.assertEqual([f["kind"] for f in found if f["announce"]], ["integrity"])
        # ...while the registry keeps one finding per endpoint, like the GUI
        self.assertEqual(len(engine.findings), 2)

    def test_beacon_needs_no_history(self):
        engine = DetectionEngine()
        start = 1_700_000_000.0
        found = []
        for i in range(BeaconDetector.MIN_EVENTS):
            found += engine.observe([_contact(ts=start + 60.0 * i)])
        beacons = [f for f in found if f["kind"] == "beacon"]
        self.assertEqual(len(beacons), 1)
        self.assertTrue(beacons[0]["label"].startswith("BEACON ~60s"))

    def test_allow_rule_silences_the_beacon(self):
        engine = DetectionEngine(RuleSet.parse(f"allow cidr {PUBLIC}/32 OURS"))
        start = 1_700_000_000.0
        found = []
        for i in range(BeaconDetector.MIN_EVENTS):
            found += engine.observe([_contact(ts=start + 60.0 * i)])
        self.assertEqual(found, [])

    def test_refreshes_of_an_open_socket_are_not_beacon_sightings(self):
        engine = DetectionEngine()
        for i in range(BeaconDetector.MIN_EVENTS + 2):
            engine.observe([_contact(ts=1_700_000_000.0 + 60.0 * i, lifecycle="active")])
        self.assertEqual(engine.beacons.beacons(), [])

    def test_shell_under_service(self):
        engine = DetectionEngine()
        found = engine.observe([_contact(lineage="systemd>nginx>sh>curl")])
        self.assertEqual([(f["kind"], f["label"]) for f in found],
                         [("parentage", "SHELL UNDER nginx")])

    def test_socket_health(self):
        engine = DetectionEngine()
        found = []
        for i, n in enumerate((10, 20, 30, 40, 50)):
            found += engine.feed_states({"CLOSE_WAIT": n}, now=1000.0 + i)
        self.assertEqual([f["kind"] for f in found], ["health"])
        self.assertIn("CLOSE_WAIT and climbing", found[0]["label"])

    def test_exposure(self):
        engine = DetectionEngine()
        found = engine.feed_listeners_opened([
            {"proto": "tcp", "ip": "0.0.0.0", "port": 22, "exposure": "WORLD", "note": "SSH",
             "process": "sshd", "pid": 1},
            {"proto": "tcp", "ip": "127.0.0.1", "port": 5432, "exposure": "LOCAL",
             "note": "PostgreSQL"},
        ])
        self.assertEqual([(f["kind"], f["subject"], f["severity"]) for f in found],
                         [("exposure", "TCP 0.0.0.0:22", "alert")])

    def test_uploads_need_history(self):
        engine = DetectionEngine()
        self.assertEqual(engine.feed_proc_io({"curl": (0, 10 ** 9)}), [])

    def test_bytes_come_from_peer_totals_and_stick(self):
        engine = DetectionEngine()
        point = _contact()
        engine.update_bytes({contact_key(point): (5, 7)})
        engine.observe([point])
        self.assertEqual((point["rx_bytes"], point["tx_bytes"]), (5, 7))
        later = _contact()
        engine.observe([later])
        self.assertEqual((later["rx_bytes"], later["tx_bytes"]), (5, 7))


    def test_contact_memory_is_bounded(self):
        engine = DetectionEngine()
        engine.MAX_CONTACTS = 10
        engine.update_bytes({f"tcp:{PUBLIC}:{p}": (1, 1) for p in range(30)})
        engine.observe([_contact(port=p, lineage="a>b") for p in range(30)])
        self.assertEqual(len(engine._memory), 10)
        self.assertNotIn(f"tcp:{PUBLIC}:0", engine._bytes)
        self.assertIn(f"tcp:{PUBLIC}:29", engine._bytes)

    def test_writes_go_through_the_sink(self):
        class Sink:
            def __init__(self):
                self.calls = []

            def __getattr__(self, name):
                return lambda *a: self.calls.append(name)

        with tempfile.TemporaryDirectory() as tmp:
            store, sink = SessionStore(os.path.join(tmp, "h.db")), Sink()
            engine = DetectionEngine(RuleSet.parse(f"cidr {PUBLIC}/32 BAD"))
            self.assertTrue(engine.attach_store(store, sink))
            engine.observe([_contact()])
            engine.update_bytes({f"tcp:{PUBLIC}:443": (1, 2)})
            engine.flush()
            engine.close()
        writes = [c for c in sink.calls if c != "touch_session"]
        self.assertEqual(writes, ["record_contacts", "record_bytes", "record_findings"])
        self.assertFalse(store.enabled)


class TestEngineBounds(unittest.TestCase):
    def test_byte_map_drops_sockets_nobody_remembers(self):
        engine = DetectionEngine()
        engine.MAX_CONTACTS = 5
        engine.observe([_contact(port=1)])
        engine.update_bytes({f"tcp:{PUBLIC}:{p}": (1, 1) for p in range(1, 20)})
        engine.update_bytes({f"tcp:{PUBLIC}:{p}": (1, 1) for p in (1, 50)})
        self.assertEqual(set(engine._bytes), {f"tcp:{PUBLIC}:1", f"tcp:{PUBLIC}:50"})

    def test_announcements_are_bounded_and_forgotten_ones_are_said_again(self):
        engine = DetectionEngine(RuleSet.parse(f"cidr {PUBLIC}/32 BAD\ncidr {OTHER}/32 BAD"))
        engine.MAX_ANNOUNCED = 1
        self.assertTrue(engine.observe([_contact(PUBLIC)])[0]["announce"])
        self.assertTrue(engine.observe([_contact(OTHER)])[0]["announce"])
        self.assertTrue(engine.observe([_contact(PUBLIC)])[0]["announce"])
        self.assertEqual(len(engine._announced), 1)

    def test_aggregated_observations_keep_the_latest_wording(self):
        from blackice.core.aggregate import ContactAggregator
        agg = ContactAggregator()
        agg.add([dict(_contact(), anomaly=["UPLOAD TO NEW DESTINATION 11.0 MB"])])
        agg.add([dict(_contact(), anomaly=["UPLOAD TO NEW DESTINATION 15.0 MB"])])
        self.assertEqual(agg.rows()[0]["observations"], ["UPLOAD TO NEW DESTINATION 15.0 MB"])


class TestEngineWithHistory(_TempDir):
    def test_new_address_then_known_on_the_next_run(self):
        engine = DetectionEngine()
        self.assertTrue(engine.attach_store(self.store()))
        point = _contact()
        engine.observe([point])
        self.assertTrue(point["new"])
        engine.close()

        engine = DetectionEngine()
        engine.attach_store(self.store())
        point = _contact()
        engine.observe([point])
        self.assertFalse(point["new"])
        engine.close()

    def test_large_upload_to_a_new_destination(self):
        engine = DetectionEngine()
        engine.attach_store(self.store())
        point = _contact()
        engine.update_bytes({contact_key(point): (0, NEW_DESTINATION_FLOOR + 1)})
        found = engine.observe([point])
        self.assertTrue(any(f["label"].startswith("UPLOAD TO NEW DESTINATION") for f in found))
        engine.close()

    def test_process_habits_learned_and_judged(self):
        engine = DetectionEngine()
        engine.attach_store(self.store())
        for i in range(25):
            engine.observe([_contact(port=1000 + i)])
        engine.close()

        engine = DetectionEngine()
        engine.attach_store(self.store())
        self.assertEqual(engine.learned_processes(), 1)
        found = engine.observe([_contact(OTHER, asn="AS65000 Elsewhere")])
        self.assertIn(("behaviour", "AS65000 NEW FOR curl"),
                      [(f["kind"], f["label"]) for f in found])
        engine.close()

    def test_findings_persist_with_their_review_state(self):
        engine = DetectionEngine(RuleSet.parse(f"cidr {PUBLIC}/32 BAD"))
        engine.attach_store(self.store())
        engine.observe([_contact()])
        key = engine.findings.rows()[0]["key"]
        engine.findings.acknowledge([key])
        engine.close()

        engine = DetectionEngine(RuleSet.parse(f"cidr {PUBLIC}/32 BAD"))
        engine.attach_store(self.store())
        self.assertEqual(engine.findings.get(key)["state"], ACKED)
        engine.observe([_contact()])
        self.assertEqual(engine.findings.get(key)["count"], 2)
        engine.close()

    def test_lifecycles_are_recorded(self):
        engine = DetectionEngine()
        engine.attach_store(self.store())
        engine.record_lifecycles([{
            "connection_id": "c1", "proto": "tcp", "local_ip": "10.0.0.2", "local_port": 40000,
            "ip": PUBLIC, "port": 443, "pid": 1, "process": "curl", "executable": "/usr/bin/curl",
            "process_started": 1.0, "first_seen": time.time(), "last_seen": time.time(),
            "closed_at": None, "lifecycle": "opened"}])
        self.assertEqual(len(engine.store.recent_lifecycles()), 1)
        engine.close()

    def test_forget_all_then_reload_judges_against_nothing(self):
        engine = DetectionEngine()
        engine.attach_store(self.store())
        engine.observe([_contact()])
        engine.close()
        engine.attach_store(self.store())
        point = _contact()
        engine.observe([point])
        self.assertFalse(point["new"])
        engine.store.clear()
        engine.reload_history()
        engine.observe([point])
        self.assertTrue(point["new"])
        self.assertEqual(engine.learned_processes(), 0)
        engine.close()

    def test_unopenable_store_leaves_the_engine_working(self):
        blocker = os.path.join(self.tmp, "file")
        open(blocker, "w").close()
        engine = DetectionEngine()
        self.assertFalse(engine.attach_store(SessionStore(os.path.join(blocker, "h.db"))))
        point = _contact()
        engine.observe([point])
        self.assertFalse(point["new"])


class TestHeadlessHistory(_TempDir):
    def _point(self, ip=PUBLIC):
        return ConnPoint(ip=ip, port=443, proto="tcp", lat=1.0, lon=2.0, label=ip,
                         ts=time.time(), process="curl", lifecycle="opened")

    def _run(self, *extra, points=None):
        watchlist = os.path.join(self.tmp, "watchlist.txt")
        if not os.path.exists(watchlist):
            open(watchlist, "w").close()
        args = build_arg_parser().parse_args(
            ["--duration", "0", "--interval", "0", "--watchlist", watchlist, *extra])
        pts = points if points is not None else [self._point()]
        out, err = io.StringIO(), io.StringIO()
        with mock.patch.object(headless.SocketScanner, "_scan_psutil",
                               return_value=(pts, [], {"ESTABLISHED": len(pts)})), \
             mock.patch("sys.stdout", new=out), mock.patch("sys.stderr", new=err):
            rc = headless.run_headless(args)
        return rc, out.getvalue(), err.getvalue()

    def test_history_db_records_and_marks_new(self):
        rc, out, err = self._run("--headless", "--history-db", self.db, "--export",
                                 os.path.join(self.tmp, "c.json"))
        self.assertEqual(rc, 0, out + err)
        self.assertIn(f"history   : {self.db} (0 contacts", out)
        with open(os.path.join(self.tmp, "c.json")) as f:
            rows = json.load(f)
        self.assertTrue(rows[0]["new"])
        self.assertTrue(rows[0]["flags"].startswith("NEW"))
        store = self.store()
        store.open()
        self.assertEqual(store.counts()[0], 1)
        store.close()

        rc, out, _err = self._run("--headless", "--history-db", self.db)
        self.assertIn(f"history   : {self.db} (1 contacts, 1 known hosts", out)

    def test_json_carries_findings(self):
        with open(os.path.join(self.tmp, "watchlist.txt"), "w") as f:
            f.write(f"cidr {PUBLIC}/32 BAD\n")
        rc, out, _err = self._run("--json")
        record = json.loads(out.splitlines()[0])
        self.assertEqual(record["findings"], [
            {"kind": "watchlist", "severity": "alert", "subject": f"{PUBLIC}:443",
             "label": "BAD", "process": "curl"}])
        self.assertEqual(record["contacts"][0]["watch"], ["BAD"])

    def test_watch_reports_detector_findings_without_changing_the_exit_code(self):
        engine_cls = headless.DetectionEngine

        def seeded(rules):
            engine = engine_cls(rules)
            for i in range(BeaconDetector.MIN_EVENTS - 1):
                engine.beacons.observe(f"tcp:{PUBLIC}:443", time.time() - 60.0 * (6 - i))
            return engine

        with mock.patch.object(headless, "DetectionEngine", side_effect=seeded):
            rc, out, _err = self._run("--watch", "--duration", "0.01")
        self.assertEqual(rc, headless.EXIT_OK, out)
        self.assertIn("[~] BEACON    BEACON ~60s", out)
        self.assertIn("findings  : 1 (1 open: 0 alert, 0 warn, 1 info)", out)

    def test_notify_only_for_warnings_and_alerts(self):
        found = [
            {"kind": "beacon", "severity": "info", "subject": f"{PUBLIC}:443",
             "label": "BEACON ~60s ±1s ×7", "process": "curl"},
            {"kind": "upload", "severity": "info", "subject": "rsync",
             "label": "UPLOAD 30.0 MB/h FROM rsync (usual ≤ 1.0 MB/h)", "process": "rsync"},
            {"kind": "health", "severity": "info", "subject": "socket table",
             "label": "40 sockets in CLOSE_WAIT and climbing (from 10)", "process": ""},
            {"kind": "binary", "severity": "warn", "subject": f"{PUBLIC}:443",
             "label": "/tmp/sshd NEW BINARY FOR sshd", "process": "sshd"},
        ]
        out = io.StringIO()
        with mock.patch.object(headless, "notify") as notify:
            headless._findings_report(found, True, out)
        self.assertEqual(notify.call_count, 1)
        text = out.getvalue()
        # Uploads and health name their subject in the label: no "— subject" tail.
        self.assertIn("[~] UPLOAD    UPLOAD 30.0 MB/h FROM rsync (usual ≤ 1.0 MB/h)\n", text)
        self.assertIn("[~] HEALTH    40 sockets in CLOSE_WAIT", text)
        self.assertIn(f"BEACON ~60s ±1s ×7 — {PUBLIC}:443 (curl)", text)

    def test_unopenable_history_is_an_error(self):
        blocker = os.path.join(self.tmp, "file")
        open(blocker, "w").close()
        rc, _out, err = self._run("--headless", "--history-db", os.path.join(blocker, "h.db"))
        self.assertEqual(rc, headless.EXIT_ERROR)
        self.assertIn("history unavailable", err)

    def test_history_without_a_headless_mode_is_refused(self):
        with mock.patch("sys.stderr", new=io.StringIO()), self.assertRaises(SystemExit) as ctx:
            main(["--history"])
        self.assertEqual(ctx.exception.code, 2)


if __name__ == "__main__":
    unittest.main()
