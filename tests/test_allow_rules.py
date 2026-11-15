"""Allow rules: `allow KIND VALUE [label]` in the watchlist suppresses what
the watch rules, the behavioural baseline and the beacon detector report for
a matching contact — everywhere the rules are consulted.

    QT_QPA_PLATFORM=offscreen python3 -m unittest discover -s tests
"""
import collections
import io
import json
import os
import shutil
import sys
import tempfile
import time
import unittest
from unittest import mock

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ.setdefault("BLACKICE_NO_MONITORS", "1")  # no resolvectl/ss -E per test window
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from PyQt6 import QtCore, QtWidgets

import blackice_traffic as bit
from blackice.core.rules import ALLOW, RuleSet, WATCHLIST_TEMPLATE

_app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([sys.argv[0]])


def _contact(ip="203.0.113.9", port=443, proto="tcp", **kw):
    point = {
        "ip": ip, "port": port, "proto": proto, "lat": 1.0, "lon": 2.0,
        "label": f"{ip}:{port} ({proto}) — Somewhere XX", "ts": time.time(),
        "process": "curl", "asn": "AS64500 Example", "state": "ESTABLISHED",
        "country": "XX", "host": "", "location": "Somewhere XX",
        "lifecycle": "opened",
    }
    point.update(kw)
    return point


class TestAllowParsing(unittest.TestCase):

    def test_every_kind_can_be_an_allow_rule(self):
        text = "\n".join(f"allow {k} {v}" for k, v in (
            ("cidr", "10.0.0.0/8"), ("port", "443"), ("asn", "AS13335"),
            ("country", "US"), ("process", "firefox"), ("host", ".example.com")))
        rules = RuleSet.parse(text)
        self.assertEqual(rules.errors, [])
        self.assertEqual(len(rules), 6)
        self.assertTrue(all(r.allow for r in rules.rules))
        self.assertEqual(rules.allow_count, 6)

    def test_allow_keyword_is_case_insensitive_and_keeps_the_label(self):
        rules = RuleSet.parse("ALLOW cidr 10.20.0.0/16 OFFICE VPN")
        rule = rules.rules[0]
        self.assertTrue(rule.allow)
        self.assertEqual((rule.kind, rule.value, rule.label),
                         ("cidr", "10.20.0.0/16", "OFFICE VPN"))
        self.assertEqual(rule.text(), "allow cidr 10.20.0.0/16 OFFICE VPN")

    def test_malformed_allow_rules_are_reported_with_line_numbers(self):
        rules = RuleSet.parse("allow\nallow bogus x\nallow cidr nope\nallow port")
        self.assertEqual(len(rules), 0)
        self.assertEqual(len(rules.errors), 4)
        self.assertTrue(rules.errors[0].startswith("line 1: allow rule has no kind"))
        self.assertIn("line 2", rules.errors[1])
        self.assertIn("line 3", rules.errors[2])
        self.assertIn("line 4", rules.errors[3])

    def test_summary_counts_allow_rules(self):
        rules = RuleSet.parse("cidr 203.0.113.0/24\nallow process firefox")
        self.assertEqual(rules.summary(), "2 rule(s) (1 allow)")
        self.assertEqual(RuleSet.parse("port 22").summary(), "1 rule(s)")

    def test_allow_include_reads_a_local_list(self):
        tmp = tempfile.mkdtemp(prefix="blackice-allow-")
        with open(os.path.join(tmp, "ok.netset"), "w") as f:
            f.write("198.51.100.0/24\n")
        rules = RuleSet.parse("cidr 0.0.0.0/0 ANYTHING\nallow include ok.netset", base_dir=tmp)
        self.assertEqual(rules.errors, [])
        self.assertEqual(rules.match({"ip": "198.51.100.7"}), [])
        self.assertEqual(rules.match({"ip": "8.8.8.8"}), ["ANYTHING"])

    def test_the_template_still_parses_clean_and_documents_allow(self):
        rules = RuleSet.parse(WATCHLIST_TEMPLATE)
        self.assertEqual((len(rules), rules.errors), (0, []))
        self.assertIn(ALLOW, WATCHLIST_TEMPLATE)


class TestAllowMatching(unittest.TestCase):
    TEXT = """
cidr 203.0.113.0/24 TEST RANGE
country RU
allow cidr 203.0.113.9/32 OUR SERVER
allow process syncthing
"""

    def setUp(self):
        self.rules = RuleSet.parse(self.TEXT)

    def test_an_allowed_contact_raises_no_watch_hit(self):
        self.assertEqual(self.rules.match({"ip": "203.0.113.9"}), [])
        self.assertEqual(self.rules.allowed({"ip": "203.0.113.9"}), ["OUR SERVER"])

    def test_neighbours_outside_the_allow_rule_still_hit(self):
        self.assertEqual(self.rules.match({"ip": "203.0.113.10"}), ["TEST RANGE"])
        self.assertEqual(self.rules.allowed({"ip": "203.0.113.10"}), [])

    def test_allow_by_process_covers_any_watch_kind(self):
        point = {"ip": "8.8.8.8", "country": "RU", "process": "syncthing"}
        self.assertEqual(self.rules.match(point), [])
        point["process"] = "curl"
        self.assertEqual(self.rules.match(point), ["COUNTRY RU"])

    def test_allow_alone_never_produces_a_hit(self):
        rules = RuleSet.parse("allow cidr 0.0.0.0/0")
        self.assertEqual(rules.match({"ip": "8.8.8.8"}), [])
        self.assertEqual(rules.allowed({"ip": "8.8.8.8"}), ["CIDR 0.0.0.0/0"])

    def test_a_rule_set_without_allows_skips_the_second_pass(self):
        rules = RuleSet.parse("port 22")
        with mock.patch.object(RuleSet, "_hits", wraps=rules._hits) as hits:
            rules.match({"ip": "8.8.8.8", "port": 22})
        self.assertEqual(hits.call_count, 1)

    def test_behavioural_labels_are_filtered_except_new_binary(self):
        point = {"ip": "8.8.8.8", "process": "syncthing"}
        labels = ["AS1 NEW FOR syncthing", "DE NEW FOR syncthing",
                  "/tmp/x NEW BINARY FOR syncthing"]
        self.assertEqual(self.rules.filter_observations(point, labels),
                         ["/tmp/x NEW BINARY FOR syncthing"])
        point["process"] = "curl"
        self.assertEqual(self.rules.filter_observations(point, labels), labels)


class TestAllowInContactsTab(unittest.TestCase):

    def _baseline(self):
        return bit.ProcessBaseline({
            "curl": {"asn": {"AS13335"}, "country": {"US"},
                     "exe": {"/usr/bin/curl"}, "hits": 100}})

    def test_allowed_contact_has_no_watch_flag_and_shows_why(self):
        tab = bit.ConnectionsTab()
        tab.set_rules(RuleSet.parse("cidr 203.0.113.0/24 RANGE\nallow cidr 203.0.113.9/32 OURS"))
        alerts = []
        tab.alertRaised.connect(lambda e, l: alerts.append(e))
        tab.add_points([_contact()])
        point = tab.points()[0]
        self.assertEqual(point["watch"], [])
        self.assertEqual(point["allow"], ["OURS"])
        self.assertIn("✓OURS", tab._flags_text(point))
        self.assertNotIn("⚑", tab._flags_text(point))
        self.assertEqual(alerts, [])

    def test_anomalies_are_suppressed_but_new_binary_and_integrity_are_not(self):
        tab = bit.ConnectionsTab()
        tab.set_process_baseline(self._baseline())
        tab.set_rules(RuleSet.parse("allow process curl"))
        noticed = []
        tab.anomalyNoticed.connect(lambda e, l: noticed.append(l))
        tab.add_points([_contact(ip="8.8.8.8", executable="/tmp/curl",
                                 exe_flags=["EXE IN /tmp"])])
        point = tab.points()[0]
        self.assertEqual(point["anomaly"], ["/tmp/curl NEW BINARY FOR curl"])
        self.assertEqual(point["exe_flags"], ["EXE IN /tmp"])
        joined = " ".join(noticed)
        self.assertIn("NEW BINARY", joined)
        self.assertIn("EXE IN /tmp", joined)
        self.assertNotIn("AS64500 NEW FOR", joined)
        self.assertNotIn("XX NEW FOR", joined)

    def test_beacon_reports_are_suppressed_while_still_measured(self):
        tab = bit.ConnectionsTab()
        tab.set_rules(RuleSet.parse("allow process curl"))
        t = 1000.0
        for _ in range(10):
            tab.add_points([_contact(ts=t)])
            t += 300.0
        point = tab.points()[0]
        self.assertIsNone(point["beacon"])
        key = "tcp:203.0.113.9:443"
        self.assertIsNotNone(tab.beacons.verdict(key))
        # Dropping the allow rule brings the report back retroactively.
        tab.set_rules(RuleSet())
        self.assertIsNotNone(tab.points()[0]["beacon"])
        self.assertEqual(tab.points()[0]["allow"], [])

    def test_reload_is_retroactive_both_ways(self):
        tab = bit.ConnectionsTab()
        tab.set_rules(RuleSet.parse("cidr 203.0.113.0/24 RANGE"))
        tab.add_points([_contact()])
        self.assertEqual(tab.points()[0]["watch"], ["RANGE"])
        tab.set_rules(RuleSet.parse("cidr 203.0.113.0/24 RANGE\nallow port 443"))
        self.assertEqual(tab.points()[0]["watch"], [])
        tab.set_rules(RuleSet.parse("cidr 203.0.113.0/24 RANGE"))
        self.assertEqual(tab.points()[0]["watch"], ["RANGE"])

    def test_host_allow_applies_once_the_name_resolves(self):
        tab = bit.ConnectionsTab()
        tab.set_rules(RuleSet.parse("cidr 203.0.113.0/24 RANGE\nallow host .ours.example"))
        tab.add_points([_contact()])
        self.assertEqual(tab.points()[0]["watch"], ["RANGE"])
        tab.set_host("203.0.113.9", "srv.ours.example")
        self.assertEqual(tab.points()[0]["watch"], [])
        self.assertEqual(tab.points()[0]["allow"], ["HOST .ours.example"])

    def test_context_menu_offers_allow_rules(self):
        tab = bit.ConnectionsTab()
        tab.add_points([_contact()])
        point = tab.points()[0]
        seen = []
        tab.watchlistAppendRequested.connect(lambda k, v, l: seen.append((k, v)))
        menu = tab.build_menu(point)
        allow = next(a.menu() for a in menu.actions() if a.text().startswith("Allow"))
        labels = [a.text() for a in allow.actions()]
        self.assertEqual(len(labels), 3)
        for action in allow.actions():
            action.trigger()
        self.assertEqual(seen, [("allow cidr", "203.0.113.9/32"),
                                ("allow asn", "AS64500"),
                                ("allow process", "curl")])

    def test_menu_skips_a_process_name_that_cannot_be_written_as_a_rule(self):
        tab = bit.ConnectionsTab()
        tab.add_points([_contact(process="Web Content")])
        menu = tab.build_menu(tab.points()[0])
        allow = next(a.menu() for a in menu.actions() if a.text().startswith("Allow"))
        self.assertFalse(any("program" in a.text() for a in allow.actions()))


class TestAllowAppendedFromMenuRoundTrips(unittest.TestCase):

    def test_append_watchlist_writes_a_parseable_allow_line(self):
        tmp = tempfile.mkdtemp(prefix="blackice-allow-mw-")
        path = os.path.join(tmp, "watchlist.txt")
        cfg = bit.AppConfig(QtCore.QSettings(os.path.join(tmp, "b.ini"),
                                             QtCore.QSettings.Format.IniFormat))
        w = bit.MainWindow(config=cfg, store=bit.SessionStore(os.path.join(tmp, "h.db")))
        try:
            w.watchlist_path = path
            w.append_watchlist("allow cidr", "203.0.113.9/32", "")
            rules = RuleSet.load(path)
            self.assertEqual(rules.errors, [])
            self.assertEqual(rules.allow_count, 1)
            self.assertEqual(rules.allowed({"ip": "203.0.113.9"}), ["CIDR 203.0.113.9/32"])
            self.assertEqual(w.conns.rules.allow_count, 1)
        finally:
            w.close()
            w.deleteLater()
            _app.processEvents()
            _app.sendPostedEvents(None, QtCore.QEvent.Type.DeferredDelete)
            shutil.rmtree(tmp, ignore_errors=True)


class TestAllowHeadless(unittest.TestCase):
    Addr = collections.namedtuple("Addr", "ip port")
    Conn = collections.namedtuple("Conn", "fd family type laddr raddr status pid")

    def _run(self, watchlist_text, *extra):
        tmp = tempfile.mkdtemp(prefix="blackice-allow-cli-")
        path = os.path.join(tmp, "watchlist.txt")
        with open(path, "w") as f:
            f.write(watchlist_text)
        conns = [self.Conn(1, 2, 1, self.Addr("0.0.0.0", 0),
                           self.Addr("203.0.113.9", 443), "ESTABLISHED", None)]
        args = bit.build_arg_parser().parse_args(
            ["--duration", "0.01", "--interval", "0", "--watchlist", path] + list(extra))
        out, err = io.StringIO(), io.StringIO()
        with mock.patch.object(bit.psutil, "net_connections", return_value=conns), \
             mock.patch.object(bit.ProcTrafficSampler, "available", return_value=False), \
             mock.patch("sys.stdout", new=out), mock.patch("sys.stderr", new=err):
            rc = bit.run_headless(args)
        return rc, out.getvalue(), err.getvalue()

    def test_watch_exit_code_ignores_an_allowed_hit(self):
        rc, _out, _err = self._run("cidr 203.0.113.0/24 RANGE\n", "--watch")
        self.assertEqual(rc, bit.EXIT_WATCHLIST)
        rc, out, _err = self._run(
            "cidr 203.0.113.0/24 RANGE\nallow cidr 203.0.113.9/32 OURS\n", "--watch")
        self.assertEqual(rc, bit.EXIT_OK)
        self.assertNotIn("WATCHLIST", out)

    def test_ndjson_says_what_was_allowed(self):
        _rc, out, _err = self._run(
            "cidr 203.0.113.0/24 RANGE\nallow cidr 203.0.113.9/32 OURS\n", "--json")
        record = json.loads(out.splitlines()[0])
        self.assertEqual(record["flagged"], [])
        self.assertEqual(record["allowed"], [
            {"ip": "203.0.113.9", "port": 443, "proto": "tcp", "allow": ["OURS"]}])

    def test_export_flags_mark_allowed_rows(self):
        agg = bit.ContactAggregator(RuleSet.parse(
            "cidr 203.0.113.0/24 RANGE\nallow cidr 203.0.113.9/32 OURS"))
        agg.add([_contact()])
        self.assertEqual(agg.rows()[0]["flags"], "✓OURS")

    def test_summary_does_not_list_an_allowed_contact_as_flagged(self):
        # Found by running against the live socket table: the end-of-run
        # summary printed "[!] ip:port — ✓LABEL" for an allowed contact.
        _rc, out, _err = self._run(
            "cidr 203.0.113.0/24 RANGE\nallow cidr 203.0.113.9/32 OURS\n")
        self.assertNotIn("[!]", out)
        _rc, out, _err = self._run("cidr 203.0.113.0/24 RANGE\n")
        self.assertIn("[!] 203.0.113.9:443 — RANGE", out)

    def test_export_keeps_alerts_apart_from_allow_labels(self):
        agg = bit.ContactAggregator(RuleSet.parse(
            "cidr 203.0.113.0/24 RANGE\nallow cidr 203.0.113.9/32 OURS"))
        agg.add([_contact(), _contact(ip="203.0.113.10")])
        rows = {r["ip"]: r for r in agg.rows()}
        self.assertEqual(rows["203.0.113.9"]["alerts"], [])
        self.assertEqual(rows["203.0.113.10"]["alerts"], ["RANGE"])

    def test_a_malformed_allow_rule_fails_headless_like_any_other(self):
        rc, _out, err = self._run("allow cidr not-a-net\n")
        self.assertEqual(rc, bit.EXIT_ERROR)
        self.assertIn("line 1", err)


if __name__ == "__main__":
    unittest.main()
