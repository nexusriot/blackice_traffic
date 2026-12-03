"""Findings: the registry, its persistence, the FINDINGS tab and the wiring
that feeds it.

    QT_QPA_PLATFORM=offscreen python3 -m unittest discover -s tests
"""
import csv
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
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from PyQt6 import QtCore, QtWidgets

import blackice_traffic as bit
from blackice.core.findings import (ACKED, ALERT, INFO, OPEN, SNOOZED, WARN, FindingsRegistry,
                                    classify, contact_findings, finding_key_label, severity_of)
from blackice.core.rules import RuleSet
from blackice.core.store import SessionStore
from blackice.ui.findings_tab import FindingsTab

_app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([sys.argv[0]])


def _contact(ip="203.0.113.9", port=443, **kw):
    point = {"ip": ip, "port": port, "proto": "tcp", "lat": 1.0, "lon": 2.0,
             "label": f"{ip}:{port} (tcp) — Somewhere XX", "ts": time.time(),
             "process": "curl", "asn": "AS64500 Example", "state": "ESTABLISHED",
             "country": "XX", "host": "", "location": "Somewhere XX", "lifecycle": "opened"}
    point.update(kw)
    return point


class TestClassification(unittest.TestCase):

    def test_kinds_of_detector_labels(self):
        self.assertEqual(classify("EXE IN /tmp"), "integrity")
        self.assertEqual(classify("/tmp/x NEW BINARY FOR sshd"), "binary")
        self.assertEqual(classify("SHELL UNDER nginx"), "parentage")
        self.assertEqual(classify("NEW PARENT cron>curl"), "parentage")
        self.assertEqual(classify("UPLOAD TO NEW DESTINATION 12.0 MB"), "upload")
        self.assertEqual(classify("BEACON ~300s ±2s ×9"), "beacon")
        self.assertEqual(classify("AS64500 NEW FOR curl"), "behaviour")

    def test_severity(self):
        self.assertEqual(severity_of("watchlist"), ALERT)
        self.assertEqual(severity_of("exposure"), ALERT)
        self.assertEqual(severity_of("integrity"), WARN)
        self.assertEqual(severity_of("parentage", "SHELL UNDER nginx"), WARN)
        self.assertEqual(severity_of("parentage", "NEW PARENT cron>curl"), INFO)
        self.assertEqual(severity_of("beacon"), INFO)

    def test_numbers_do_not_split_a_finding(self):
        self.assertEqual(finding_key_label("BEACON ~300s ±2s ×9"),
                         finding_key_label("BEACON ~301s ±1s ×12"))
        self.assertEqual(finding_key_label("UPLOAD TO NEW DESTINATION 11.0 MB"),
                         finding_key_label("UPLOAD TO NEW DESTINATION 40.2 MB"))
        self.assertEqual(finding_key_label("UPLOAD 25.0 MB/h FROM rsync (usual ≤ 1.0 MB/h)"),
                         "UPLOAD/h rsync")
        self.assertEqual(finding_key_label("40 sockets in CLOSE_WAIT and climbing (from 33) — x"),
                         "CLOSE_WAIT climbing")


class TestRegistry(unittest.TestCase):

    def setUp(self):
        self.reg = FindingsRegistry()

    def test_repeats_are_counted_not_duplicated(self):
        row, fresh = self.reg.record("watchlist", "203.0.113.9:443", "RANGE", ts=100)
        self.assertTrue(fresh)
        row2, fresh2 = self.reg.record("watchlist", "203.0.113.9:443", "RANGE", ts=160)
        self.assertFalse(fresh2)
        self.assertIs(row, row2)
        self.assertEqual((len(self.reg), row["count"], row["first_seen"], row["last_seen"]),
                         (1, 2, 100, 160))

    def test_latest_wording_wins_under_one_key(self):
        self.reg.record("beacon", "s", "BEACON ~300s ±2s ×7")
        row, _ = self.reg.record("beacon", "s", "BEACON ~299s ±1s ×8")
        self.assertEqual(len(self.reg), 1)
        self.assertEqual(row["label"], "BEACON ~299s ±1s ×8")

    def test_acknowledged_stays_quiet_when_it_recurs(self):
        row, _ = self.reg.record("watchlist", "s", "RANGE", ts=100)
        self.assertTrue(self.reg.needs_attention())
        self.reg.acknowledge([row["key"]], now=110)
        self.reg.record("watchlist", "s", "RANGE", ts=120)
        self.assertEqual(row["state"], ACKED)
        self.assertEqual(row["count"], 2)
        self.assertFalse(self.reg.needs_attention())

    def test_info_alone_does_not_light_the_pip(self):
        self.reg.record("beacon", "s", "BEACON ~300s")
        self.assertFalse(self.reg.needs_attention())
        self.assertEqual(self.reg.counts()["open"], 1)

    def test_snooze_reopens_only_what_recurred(self):
        a, _ = self.reg.record("watchlist", "a", "X", ts=100)
        b, _ = self.reg.record("watchlist", "b", "X", ts=100)
        self.reg.snooze([a["key"], b["key"]], seconds=50, now=110)
        self.assertEqual(self.reg.counts()["snoozed"], 2)
        self.reg.record("watchlist", "a", "X", ts=130)
        self.assertEqual(self.reg.expire_snoozes(now=150), [])
        self.assertEqual(sorted(self.reg.expire_snoozes(now=161)), sorted([a["key"], b["key"]]))
        self.assertEqual((a["state"], b["state"]), (OPEN, ACKED))

    def test_reopen(self):
        row, _ = self.reg.record("watchlist", "s", "X")
        self.reg.acknowledge([row["key"]])
        self.reg.reopen([row["key"]])
        self.assertEqual(row["state"], OPEN)

    def test_rows_are_ordered_open_then_severity_then_recency(self):
        self.reg.record("beacon", "1", "BEACON", ts=300)
        self.reg.record("watchlist", "2", "X", ts=100)
        self.reg.record("integrity", "3", "EXE DELETED", ts=200)
        acked, _ = self.reg.record("watchlist", "4", "X", ts=400)
        self.reg.acknowledge([acked["key"]])
        self.assertEqual([r["subject"] for r in self.reg.rows()], ["2", "3", "1", "4"])
        self.assertEqual([r["subject"] for r in self.reg.rows(include_reviewed=False)],
                         ["2", "3", "1"])

    def test_eviction_drops_reviewed_before_open(self):
        self.reg.MAX_FINDINGS = 3
        keep, _ = self.reg.record("watchlist", "open-old", "X", ts=1)
        reviewed, _ = self.reg.record("watchlist", "reviewed", "X", ts=5)
        self.reg.acknowledge([reviewed["key"]])
        self.reg.record("watchlist", "b", "X", ts=6)
        self.reg.record("watchlist", "c", "X", ts=7)
        self.assertIsNotNone(self.reg.get(keep["key"]))
        self.assertIsNone(self.reg.get(reviewed["key"]))

    def test_dirty_tracking(self):
        row, _ = self.reg.record("watchlist", "s", "X")
        self.assertEqual([r["key"] for r in self.reg.take_dirty()], [row["key"]])
        self.assertEqual(self.reg.take_dirty(), [])
        self.reg.acknowledge([row["key"]])
        self.assertEqual(self.reg.take_dirty()[0]["state"], ACKED)

    def test_merge_adds_counts_and_keeps_the_later_decision(self):
        row, _ = self.reg.record("watchlist", "s", "X", ts=500)
        stored = dict(row, count=4, first_seen=10.0, last_seen=50.0, state=ACKED, changed=900.0)
        older = dict(row, key="watchlist|t|X", subject="t", state=ACKED, changed=1.0)
        self.reg.merge([stored, older])
        self.assertEqual((row["count"], row["first_seen"], row["last_seen"], row["state"]),
                         (5, 10.0, 500, ACKED))
        self.assertEqual(len(self.reg), 2)

    def test_contact_findings_carry_the_endpoint(self):
        items = contact_findings(_contact(lineage="systemd>nginx>sh>curl"), ["SHELL UNDER nginx"])
        self.assertEqual(items[0]["kind"], "parentage")
        self.assertEqual(items[0]["subject"], "203.0.113.9:443")
        self.assertEqual(items[0]["process"], "curl")
        self.assertEqual(items[0]["detail"]["lineage"], "systemd>nginx>sh>curl")


class TestMergeDoesNotDoubleCount(unittest.TestCase):
    """History toggled off and on again re-reads findings this session wrote:
    the stored count is a copy of ours, not more sightings."""

    def test_a_reattached_store_is_not_added_twice(self):
        reg = FindingsRegistry()
        reg.record("watchlist", "s", "RANGE", ts=100)
        reg.record("watchlist", "s", "RANGE", ts=110)
        stored = reg.take_dirty()               # written to the store
        reg.record("watchlist", "s", "RANGE", ts=120)  # seen while history was off
        reg.merge(stored)                       # history back on
        self.assertEqual(reg.rows()[0]["count"], 3)

    def test_earlier_sessions_still_add_up(self):
        earlier = FindingsRegistry()
        earlier.record("watchlist", "s", "RANGE", ts=50)
        stored = earlier.take_dirty()
        reg = FindingsRegistry()
        reg.record("watchlist", "s", "RANGE", ts=100)
        reg.merge(stored)
        self.assertEqual(reg.rows()[0]["count"], 2)
        self.assertEqual(reg.rows()[0]["first_seen"], 50)

    def test_clear_forgets_what_was_written(self):
        reg = FindingsRegistry()
        reg.record("watchlist", "s", "RANGE", ts=100)
        stored = reg.take_dirty()
        reg.clear()
        reg.record("watchlist", "s", "RANGE", ts=200)
        reg.merge(stored)
        self.assertEqual(reg.rows()[0]["count"], 2)


class TestFindingsStore(unittest.TestCase):

    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="blackice-findings-")
        self.store = SessionStore(os.path.join(self.tmp, "h.db"))
        self.assertTrue(self.store.open(), self.store.error)

    def tearDown(self):
        self.store.close()
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_round_trip(self):
        reg = FindingsRegistry()
        row, _ = reg.record("watchlist", "203.0.113.9:443", "RANGE", process="curl",
                            detail={"ip": "203.0.113.9", "port": 443})
        reg.snooze([row["key"]], seconds=60)
        self.store.record_findings(reg.take_dirty())
        loaded = self.store.load_findings()
        self.assertEqual(len(loaded), 1)
        for field in ("key", "kind", "severity", "subject", "label", "process", "count",
                      "state", "snooze_until"):
            self.assertEqual(loaded[0][field], row[field], field)
        self.assertEqual(loaded[0]["detail"], {"ip": "203.0.113.9", "port": 443})

    def test_forget_and_retention_cover_findings(self):
        reg = FindingsRegistry()
        reg.record("watchlist", "new", "X")
        reg.record("watchlist", "old", "X", ts=time.time() - 40 * 86400)
        self.store.record_findings(reg.take_dirty())
        self.store.purge()
        self.assertEqual([r["subject"] for r in self.store.load_findings()], ["new"])
        self.store.clear()
        self.assertEqual(self.store.load_findings(), [])

    def test_a_v4_database_gains_the_table(self):
        path = os.path.join(self.tmp, "old.db")
        db = sqlite3.connect(path)
        for step in (1, 2, 3, 4):
            getattr(SessionStore, f"_to_v{step}")(db)
        db.execute("PRAGMA user_version = 4")
        db.commit()
        db.close()
        store = SessionStore(path)
        self.assertTrue(store.open(), store.error)
        self.assertEqual(SessionStore.schema_version(store._db), SessionStore.SCHEMA_VERSION)
        self.assertEqual(store.load_findings(), [])
        store.close()

    def test_the_writer_accepts_findings(self):
        self.assertIn("record_findings", bit.StoreWriter.WRITES)

    def test_the_engine_sink_queues_writes_and_refuses_anything_else(self):
        writer = bit.StoreWriter(self.store)  # not started: writes happen at once
        sink = bit.WriterSink(writer)
        sink.record_findings([dict(FindingsRegistry().record("watchlist", "s", "RANGE")[0])])
        self.assertEqual(len(self.store.load_findings()), 1)
        with self.assertRaises(AttributeError):
            sink.clear  # FORGET ALL is not a write the engine may queue


class TestContactsRaiseFindings(unittest.TestCase):

    def _collect(self, tab):
        seen = []
        tab.findingsRaised.connect(seen.extend)
        return seen

    def test_watch_hit_is_a_watchlist_finding(self):
        tab = bit.ConnectionsTab()
        tab.set_rules(RuleSet.parse("cidr 203.0.113.0/24 RANGE"))
        seen = self._collect(tab)
        tab.add_points([_contact()])
        self.assertEqual([(f["kind"], f["subject"], f["label"]) for f in seen],
                         [("watchlist", "203.0.113.9:443", "RANGE")])

    def test_allowed_contact_raises_nothing(self):
        tab = bit.ConnectionsTab()
        tab.set_rules(RuleSet.parse("cidr 203.0.113.0/24 RANGE\nallow process curl"))
        seen = self._collect(tab)
        tab.add_points([_contact()])
        self.assertEqual(seen, [])

    def test_exe_flag_finding_keeps_the_raw_flag(self):
        tab = bit.ConnectionsTab()
        seen = self._collect(tab)
        tab.add_points([_contact(exe_flags=["EXE IN /tmp"])])
        self.assertEqual([(f["kind"], f["label"], f["process"]) for f in seen],
                         [("integrity", "EXE IN /tmp", "curl")])

    def test_every_sighting_is_reported_but_logged_once(self):
        tab = bit.ConnectionsTab()
        tab.set_rules(RuleSet.parse("cidr 203.0.113.0/24 RANGE"))
        seen = self._collect(tab)
        logged = []
        tab.anomalyNoticed.connect(lambda e, l: logged.append(l))
        tab.add_points([_contact(exe_flags=["EXE DELETED"])])
        tab.add_points([_contact(exe_flags=["EXE DELETED"], lifecycle="ongoing")])
        self.assertEqual(sorted(f["kind"] for f in seen),
                         ["integrity", "integrity", "watchlist", "watchlist"])
        self.assertEqual(len(logged), 1)
        reg = FindingsRegistry()
        for item in seen:
            reg.record(**item)
        self.assertEqual(sorted(r["count"] for r in reg.rows()), [2, 2])

    def test_shell_under_a_server_is_a_parentage_finding(self):
        tab = bit.ConnectionsTab()
        seen = self._collect(tab)
        tab.add_points([_contact(lineage="systemd>nginx>sh>curl", parent="sh")])
        self.assertIn(("parentage", "SHELL UNDER nginx"),
                      [(f["kind"], f["label"]) for f in seen])


class TestFindingsTab(unittest.TestCase):

    def setUp(self):
        self.reg = FindingsRegistry()
        self.tab = FindingsTab(self.reg)
        self.watch, _ = self.reg.record("watchlist", "203.0.113.9:443", "RANGE", process="curl",
                                        detail={"ip": "203.0.113.9"})
        self.integ, _ = self.reg.record("integrity", "203.0.113.9:443", "EXE IN /tmp",
                                        process="curl", detail={"ip": "203.0.113.9"})
        self.tab.refresh()

    def _shown(self):
        return [self.tab.proxy.index(r, FindingsTab.C_FINDING).data()
                for r in range(self.tab.proxy.rowCount())]

    def test_open_findings_are_listed_most_urgent_first(self):
        self.assertEqual(self._shown(), ["RANGE", "EXE IN /tmp"])
        self.assertIn("2 open (1 alert, 1 warn", self.tab.summary.text())

    def test_reviewed_findings_hide_until_asked_for(self):
        changed = []
        self.tab.changed.connect(lambda: changed.append(1))
        self.tab.acknowledge([self.watch["key"]])
        self.assertEqual(self._shown(), ["EXE IN /tmp"])
        self.assertEqual(changed, [1])
        self.tab.show_reviewed.setChecked(True)
        self.assertEqual(sorted(self._shown()), ["EXE IN /tmp", "RANGE"])

    def test_buttons_act_on_the_selection(self):
        self.tab.view.selectRow(0)
        self.tab.snooze_btn.click()
        self.assertEqual(self.watch["state"], SNOOZED)
        self.tab.ack_all_btn.click()
        self.assertEqual(self.integ["state"], ACKED)
        self.assertEqual(self.tab.proxy.rowCount(), 0)

    def test_updates_in_place(self):
        self.reg.record("watchlist", "203.0.113.9:443", "RANGE")
        self.tab.refresh()
        self.assertEqual(self.tab.model.rowCount(), 2)
        self.assertEqual(self.tab.proxy.index(0, FindingsTab.C_COUNT).data(), "2")

    def test_allow_is_offered_only_where_allow_rules_apply(self):
        labels = [a.text() for a in self.tab.build_menu(self.watch).actions()]
        self.assertIn("Allow — stop flagging", labels)
        labels = [a.text() for a in self.tab.build_menu(self.integ).actions()]
        self.assertNotIn("Allow — stop flagging", labels)

    def test_allow_appends_a_rule_and_acknowledges(self):
        seen = []
        self.tab.watchlistAppendRequested.connect(lambda k, v, l: seen.append((k, v)))
        menu = self.tab.build_menu(self.watch)
        allow = next(a.menu() for a in menu.actions() if a.text().startswith("Allow"))
        next(a for a in allow.actions() if a.text().startswith("this address")).trigger()
        self.assertEqual(seen, [("allow cidr", "203.0.113.9/32")])
        self.assertEqual(self.watch["state"], ACKED)

    def test_dns_findings_offer_the_domain_and_a_burst_offers_nothing(self):
        tunnel, _ = self.reg.record("dns", "t.example",
                                    "DNS TUNNEL-LIKE 20 high-entropy names under t.example in 10m",
                                    detail={"examples": ["a.t.example"]})
        burst, _ = self.reg.record("dns", "resolver", "DNS NXDOMAIN BURST 25 unknown domains in 5m")
        seen = []
        self.tab.watchlistAppendRequested.connect(lambda k, v, l: seen.append((k, v)))
        allow = next(a.menu() for a in self.tab.build_menu(tunnel).actions()
                     if a.text().startswith("Allow"))
        self.assertEqual([a.text() for a in allow.actions()], ["this domain (t.example)"])
        allow.actions()[0].trigger()
        self.assertEqual(seen, [("allow host", "t.example")])
        self.assertEqual(tunnel["state"], ACKED)
        labels = [a.text() for a in self.tab.build_menu(burst).actions()]
        self.assertNotIn("Allow — stop flagging", labels)  # no empty submenu
        self.assertIn("e.g. a.t.example", FindingsTab.describe(tunnel))

    def test_export_lists_every_finding(self):
        self.tab.acknowledge([self.watch["key"]])
        path = os.path.join(tempfile.mkdtemp(prefix="blackice-fx-"), "f.csv")
        self.tab.export_csv(path)
        with open(path, newline="") as f:
            rows = list(csv.reader(f))
        self.assertEqual(rows[0][:3], ["severity", "kind", "subject"])
        self.assertEqual(len(rows), 3)


class TestMainWindowFindings(unittest.TestCase):

    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="blackice-findings-mw-")
        self.windows = []

    def tearDown(self):
        for w in self.windows:
            w._quitting = True  # with the tray on, close() would only hide it
            w.close()
            w.deleteLater()
        _app.processEvents()
        _app.sendPostedEvents(None, QtCore.QEvent.Type.DeferredDelete)
        shutil.rmtree(self.tmp, ignore_errors=True)

    def _window(self):
        cfg = bit.AppConfig(QtCore.QSettings(os.path.join(self.tmp, "b.ini"),
                                             QtCore.QSettings.Format.IniFormat))
        w = bit.MainWindow(config=cfg, store=SessionStore(os.path.join(self.tmp, "h.db")))
        w.watchlist_path = os.path.join(self.tmp, "watchlist.txt")
        w.conns.resolve_hosts = False
        self.windows.append(w)
        return w

    def _hit(self, w, ip="203.0.113.9"):
        w.conns.set_rules(RuleSet.parse("cidr 203.0.113.0/24 RANGE"))
        w.conns.add_points([_contact(ip=ip)])

    def _tab_text(self, w):
        return w.tabs.tabText(w.tabs.indexOf(w.find_tab))

    def test_a_watch_hit_shows_on_the_tab_badge_and_clears_on_ack(self):
        w = self._window()
        self.assertEqual(self._tab_text(w), "FINDINGS")
        self._hit(w)
        self.assertEqual(self._tab_text(w), "FINDINGS · 1")
        w.find_tab.acknowledge([r["key"] for r in w.findings.rows()])
        self.assertEqual(self._tab_text(w), "FINDINGS")

    def test_findings_are_raised_while_frozen(self):
        w = self._window()
        w._on_freeze(True)
        w.conns.set_rules(RuleSet.parse("cidr 203.0.113.0/24 RANGE"))
        w._on_points([_contact()])
        # The engine judges every scan; only the table holds still…
        self.assertEqual(len(w.findings), 1)
        self.assertEqual(w.conns.model.rowCount(), 0)
        self.assertEqual(self._tab_text(w), "FINDINGS · 1")
        w._on_freeze(False)
        w._on_points([_contact()])
        # …and catches up on the first scan after it, counting both sightings.
        self.assertEqual(w.conns.model.rowCount(), 1)
        self.assertEqual(w.findings.rows()[0]["count"], 2)

    def test_toggling_history_twice_does_not_double_counts(self):
        w = self._window()
        w.dash.history_btn.setChecked(True)
        self._hit(w)
        w.conns.add_points([_contact()])
        w.dash.history_btn.setChecked(False)
        w.dash.history_btn.setChecked(True)
        self.assertEqual(w.findings.rows()[0]["count"], 2)
        w.dash.history_btn.setChecked(False)

    def test_forget_all_also_forgets_what_history_taught(self):
        w = self._window()
        w.dash.history_btn.setChecked(True)
        w.conns.add_points([_contact(ip="8.8.8.8")])
        w.writer.drain()
        w.dash.history_btn.setChecked(False)
        w.dash.history_btn.setChecked(True)   # 8.8.8.8 is now in the baseline
        w.conns.add_points([_contact(ip="8.8.8.8")])
        self.assertFalse(w.conns.points()[0]["new"])
        with mock.patch.object(QtWidgets.QMessageBox, "question",
                               return_value=QtWidgets.QMessageBox.StandardButton.Yes):
            w.history._confirm_forget()
        self.assertTrue(w.conns.points()[0]["new"])  # re-judged against an empty past
        self.assertEqual(w.engine.baseline, set())
        w.dash.history_btn.setChecked(False)

    def test_tray_pip_follows_open_findings(self):
        w = self._window()
        with mock.patch.object(QtWidgets.QSystemTrayIcon, "isSystemTrayAvailable", return_value=True):
            w.dash.tray_btn.setChecked(True)
        icons = []
        with mock.patch("blackice.ui.mainwindow.tray_icon", side_effect=lambda a=False: (icons.append(a), bit.tray_icon(a))[1]):
            self._hit(w)
            w.find_tab.acknowledge([r["key"] for r in w.findings.rows()])
        self.assertEqual(icons[-1], False)
        self.assertIn(True, icons)
        self.assertIn("0 open finding(s)", w.tray.toolTip())

    def test_exposure_becomes_a_finding(self):
        w = self._window()
        w._on_listeners_opened([{"proto": "tcp", "ip": "0.0.0.0", "port": 22,
                                 "exposure": bit.EXPOSURE_WORLD, "note": "REMOTE SHELL",
                                 "process": "sshd", "pid": 1}])
        rows = w.findings.rows()
        self.assertEqual([(r["kind"], r["subject"], r["severity"]) for r in rows],
                         [("exposure", "TCP 0.0.0.0:22", ALERT)])

    def test_findings_and_their_review_survive_a_restart_with_history(self):
        w = self._window()
        w.dash.history_btn.setChecked(True)
        self._hit(w)
        w.find_tab.acknowledge([r["key"] for r in w.findings.rows()])
        w.close()
        w2 = self._window()
        w2.dash.history_btn.setChecked(True)
        rows = w2.findings.rows()
        self.assertEqual([(r["subject"], r["state"]) for r in rows], [("203.0.113.9:443", ACKED)])
        self.assertEqual(self._tab_text(w2), "FINDINGS")

    def test_findings_raised_before_history_was_on_are_kept(self):
        w = self._window()
        self._hit(w)
        w.dash.history_btn.setChecked(True)
        w.writer.drain()
        self.assertEqual(len(w.store.load_findings()), 1)

    def test_nothing_is_written_while_history_is_off(self):
        w = self._window()
        self._hit(w)
        w._ui_tick()
        w.close()
        self.assertFalse(os.path.exists(os.path.join(self.tmp, "h.db")))

    def test_forget_all_forgets_findings(self):
        w = self._window()
        w.dash.history_btn.setChecked(True)
        self._hit(w)
        with mock.patch.object(QtWidgets.QMessageBox, "question",
                               return_value=QtWidgets.QMessageBox.StandardButton.Yes):
            w.history._confirm_forget()
        self.assertEqual(len(w.findings), 0)
        w.writer.drain()
        self.assertEqual(w.store.load_findings(), [])

    def test_saved_tab_is_the_name_without_the_badge(self):
        w = self._window()
        w.dash.config_btn.setChecked(True)
        self._hit(w)
        w.tabs.setCurrentWidget(w.find_tab)
        w.save_state()
        self.assertEqual(w.cfg.get("window/tab", "", str), "FINDINGS")
        w2 = self._window()
        self.assertIs(w2.tabs.currentWidget(), w2.find_tab)

    def test_drill_down_by_address(self):
        w = self._window()
        self._hit(w)
        self._hit(w, ip="203.0.113.10")
        w.find_tab.drillDown.emit("ip", "203.0.113.1")
        self.assertIs(w.tabs.currentWidget(), w.conns)
        self.assertEqual(w.conns.proxy.rowCount(), 0)
        w.find_tab.drillDown.emit("ip", "203.0.113.10")
        self.assertEqual(w.conns.proxy.rowCount(), 1)


if __name__ == "__main__":
    unittest.main()
