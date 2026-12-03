"""DNS signals: tunnel-like names, NXDOMAIN bursts and the per-program domain
baseline — the detectors, the monitor feeding them, and both front-ends.

    QT_QPA_PLATFORM=offscreen python3 -m unittest discover -s tests
"""
import io
import json
import os
import random
import shutil
import string
import sys
import tempfile
import time
import unittest
from unittest import mock

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ.setdefault("BLACKICE_NO_MONITORS", "1")
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from PyQt6 import QtCore, QtWidgets  # noqa: E402

# Before the QApplication: QtWebEngine (the MAP tab, when installed) must be
# imported first or it cannot share GL contexts.
from blackice.ui import map_tab  # noqa: E402,F401
from blackice.cli import headless  # noqa: E402
from blackice.cli.main import build_arg_parser  # noqa: E402
from blackice.core.detect import DnsSignals, ProcessBaseline, base_domain, tunnel_like  # noqa: E402
from blackice.core.detect.dns import is_local_name  # noqa: E402
from blackice.core.engine import DetectionEngine  # noqa: E402
from blackice.core.findings import WARN, INFO, classify, finding_key_label  # noqa: E402
from blackice.core.model import ConnPoint  # noqa: E402
from blackice.core.rules import RuleSet  # noqa: E402
from blackice.core.sensors.dnswatch import DnsMonitor, parse_monitor_query  # noqa: E402
from blackice.core.store import SessionStore  # noqa: E402

_app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([sys.argv[0]])

NX = 3
_rng = random.Random(1234)


def encoded(n: int = 40) -> str:
    """A label shaped like base32 payload."""
    return "".join(_rng.choice(string.ascii_lowercase + "234567") for _ in range(n))


def tunnel_names(base: str, count: int):
    return [f"{encoded()}.{encoded(12)}.{base}" for _ in range(count)]


class TestNames(unittest.TestCase):
    def test_base_domain(self):
        self.assertEqual(base_domain("a.b.example.com."), "example.com")
        self.assertEqual(base_domain("x.example.co.uk"), "example.co.uk")
        self.assertEqual(base_domain("example.org"), "example.org")
        self.assertEqual(base_domain("WWW.Example.COM"), "example.com")

    def test_encoded_payloads_look_like_tunnels(self):
        for name in tunnel_names("t.example", 5):
            self.assertTrue(tunnel_like(name), name)
        self.assertTrue(tunnel_like("a" * 55 + ".example.com"))  # near the label limit

    def test_ordinary_names_do_not(self):
        for name in ("www.google.com", "updates.example.com",
                     "d3c7f2a91b2e4.cloudfront.net",
                     "e1234.dscb.akamaiedge.net",
                     "safebrowsing-cache.googleapis.com",
                     "mobile-collector.newrelic.com",
                     "4.3.2.1.123.45.67.89.zen.spamhaus.org",  # DNSBL: digits
                     "example.com"):
            self.assertFalse(tunnel_like(name), name)

    def test_local_names_are_out_of_scope(self):
        for name in ("printer", "nas.local", "router.lan", "1.0.168.192.in-addr.arpa",
                     "host.home.arpa"):
            self.assertTrue(is_local_name(name), name)
        self.assertFalse(is_local_name("example.com"))


class TestTunnelSignal(unittest.TestCase):
    def test_reported_once_enough_distinct_names_pile_up(self):
        d = DnsSignals()
        names = tunnel_names("tunnel.example", d.TUNNEL_MIN_NAMES)
        out = []
        for i, name in enumerate(names):
            out += d.feed(name, 0, 1000.0 + i)
        self.assertEqual(len(out), 1)
        self.assertEqual(out[0]["subject"], "tunnel.example")
        self.assertIn(f"{d.TUNNEL_MIN_NAMES} high-entropy names under tunnel.example",
                      out[0]["label"])
        self.assertEqual(len(out[0]["examples"]), d.EXAMPLES)

    def test_the_same_name_again_is_not_a_new_name(self):
        d = DnsSignals()
        name = tunnel_names("tunnel.example", 1)[0]
        out = []
        for i in range(d.TUNNEL_MIN_NAMES * 2):
            out += d.feed(name, 0, 1000.0 + i)
        self.assertEqual(out, [])

    def test_names_outside_the_window_do_not_count(self):
        d = DnsSignals()
        out = []
        for i, name in enumerate(tunnel_names("slow.example", d.TUNNEL_MIN_NAMES)):
            out += d.feed(name, 0, 1000.0 + i * (d.TUNNEL_WINDOW / 5))
        self.assertEqual(out, [])

    def test_repeats_are_rate_limited(self):
        d = DnsSignals()
        out = []
        for i, name in enumerate(tunnel_names("tunnel.example", d.TUNNEL_MIN_NAMES * 3)):
            out += d.feed(name, 0, 1000.0 + i)
        self.assertEqual(len(out), 1)
        out = d.feed(tunnel_names("tunnel.example", 1)[0], 0, 1000.0 + d.REPEAT + 1)
        self.assertEqual(len(out), 0)  # the window emptied meanwhile: one name is not a pile

    def test_spread_over_many_domains_is_not_a_tunnel(self):
        d = DnsSignals()
        out = []
        for i in range(d.TUNNEL_MIN_NAMES * 2):
            out += d.feed(tunnel_names(f"site{i}.example", 1)[0], 0, 1000.0 + i)
        self.assertEqual(out, [])


class TestNxdomainSignal(unittest.TestCase):
    def test_failures_across_many_domains(self):
        d = DnsSignals()
        out = []
        for i in range(d.NX_MIN_DOMAINS):
            out += d.feed(f"{encoded(12)}.com", NX, 1000.0 + i)
        self.assertEqual(len(out), 1)
        self.assertEqual(out[0]["subject"], "resolver")
        self.assertTrue(out[0]["label"].startswith(f"DNS NXDOMAIN BURST {d.NX_MIN_DOMAINS}"))

    def test_failures_under_one_domain_are_a_typo_not_a_dga(self):
        d = DnsSignals()
        out = []
        for i in range(d.NX_MIN_DOMAINS * 3):
            out += d.feed(f"host{i}.corp-example.com", NX, 1000.0 + i)
        self.assertEqual(out, [])

    def test_successful_and_local_lookups_do_not_count(self):
        d = DnsSignals()
        out = []
        for i in range(d.NX_MIN_DOMAINS * 2):
            out += d.feed(f"{encoded(12)}.com", 0, 1000.0 + i)
            out += d.feed(f"box{i}", NX, 1000.0 + i)
            out += d.feed(f"box{i}.lan", NX, 1000.0 + i)
        self.assertEqual(out, [])


class TestDnsBounds(unittest.TestCase):
    def test_failures_age_out_of_the_window(self):
        d = DnsSignals()
        out = []
        for i in range(d.NX_MIN_DOMAINS - 1):
            out += d.feed(f"{encoded(12)}.com", NX, 1000.0 + i)
        out += d.feed(f"{encoded(12)}.com", NX, 1000.0 + d.NX_WINDOW + 60)
        self.assertEqual(out, [])
        self.assertEqual(len(d._nx), 1)

    def test_tracked_domains_are_bounded(self):
        d = DnsSignals()
        d.MAX_BASES = 3
        for i in range(10):
            d.feed(tunnel_names(f"s{i}.example", 1)[0], 0, 1000.0 + i)
        self.assertEqual(list(d._tunnel), ["s7.example", "s8.example", "s9.example"])

    def test_short_or_plain_subdomains_are_not_encoded(self):
        self.assertFalse(tunnel_like("abc.example.com"))
        self.assertFalse(tunnel_like("my-favourite-product-name.example.com"))


class TestFindingsShape(unittest.TestCase):
    def test_kind_severity_and_dedupe(self):
        tunnel = "DNS TUNNEL-LIKE 22 high-entropy names under t.example in 10m"
        burst = "DNS NXDOMAIN BURST 31 unknown domains in 5m"
        self.assertEqual(classify(tunnel), "dns")
        self.assertEqual(finding_key_label(tunnel), "DNS TUNNEL-LIKE t.example")
        self.assertEqual(finding_key_label(burst), "DNS NXDOMAIN BURST")
        engine = DetectionEngine()
        found = engine.feed_dns((n, 0, 1000.0 + i) for i, n in
                                enumerate(tunnel_names("t.example", DnsSignals.TUNNEL_MIN_NAMES)))
        self.assertEqual([(f["kind"], f["severity"], f["announce"]) for f in found],
                         [("dns", WARN, True)])
        found = engine.feed_dns((f"{encoded(12)}.net", NX, 2000.0 + i)
                                for i in range(DnsSignals.NX_MIN_DOMAINS))
        self.assertEqual([(f["kind"], f["severity"]) for f in found], [("dns", INFO)])

    def test_an_allow_host_rule_silences_the_domain(self):
        engine = DetectionEngine(RuleSet.parse("allow host t.example TELEMETRY"))
        found = engine.feed_dns((n, 0, 1000.0 + i) for i, n in
                                enumerate(tunnel_names("t.example", DnsSignals.TUNNEL_MIN_NAMES)))
        self.assertEqual(found, [])


class TestMonitorQueries(unittest.TestCase):
    def test_parse(self):
        self.assertEqual(parse_monitor_query(
            {"state": "failure", "rcode": 3, "question": [{"type": 1, "name": "nx.example."}]}),
            ("nx.example", 3))
        self.assertEqual(parse_monitor_query(
            {"state": "success", "rcode": 0, "question": [{"type": 28, "name": "a.example"}],
             "answer": []}), ("a.example", 0))
        self.assertIsNone(parse_monitor_query({"ready": True}))
        self.assertIsNone(parse_monitor_query({"state": "success", "question": []}))

    def test_the_monitor_queues_every_query(self):
        lines = ['{"ready":true}',
                 json.dumps({"state": "failure", "rcode": 3,
                             "question": [{"class": 1, "type": 1, "name": "nx.example"}]}),
                 json.dumps({"state": "success", "rcode": 0,
                             "question": [{"class": 1, "type": 1, "name": "ok.example"}],
                             "answer": [{"rr": {"key": {"class": 1, "type": 1,
                                                        "name": "ok.example"},
                                                "address": [192, 0, 2, 1]}}]})]
        script = f"for line in {lines!r}: print(line, flush=True)\n"
        monitor = DnsMonitor(command=[sys.executable, "-c", script])
        monitor.run()
        drained = monitor.drain_queries()
        self.assertEqual([(n, rc) for n, rc, _ts in drained], [("nx.example", 3), ("ok.example", 0)])
        self.assertEqual(monitor.drain_queries(), [])


class TestDomainBaseline(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="blackice-dns-")
        self.addCleanup(shutil.rmtree, self.tmp, True)
        self.db = os.path.join(self.tmp, "h.db")

    @staticmethod
    def contact(domain, port=443):
        return {"ip": "8.8.8.8", "port": port, "proto": "tcp", "ts": time.time(),
                "process": "curl", "asn": "AS64500 Example", "country": "XX",
                "domain": domain, "lifecycle": "opened"}

    def test_a_domain_this_program_never_looked_up(self):
        store = SessionStore(self.db)
        self.assertTrue(store.open(), store.error)
        store.record_contacts([self.contact(f"api{i}.usual.example", 1000 + i)
                               for i in range(ProcessBaseline.MIN_DOMAIN_OBSERVATIONS)])
        profiles = store.process_profiles()
        store.close()
        self.assertEqual(profiles["curl"]["domains"], {"usual.example"})
        baseline = ProcessBaseline(profiles)
        self.assertEqual(baseline.judge(self.contact("cdn.usual.example")), [])
        self.assertEqual(baseline.judge(self.contact("x.elsewhere.example")),
                         ["DOMAIN elsewhere.example NEW FOR curl"])

    def test_a_long_connection_is_one_lookup_not_one_per_scan(self):
        store = SessionStore(self.db)
        store.open()
        point = self.contact("api.usual.example")
        store.record_contacts([dict(point, lifecycle="opened")])
        for _ in range(30):
            store.record_contacts([dict(point, lifecycle="ongoing")])
        profiles = store.process_profiles()
        store.close()
        self.assertEqual(profiles["curl"]["domain_hits"], 1)

    def test_too_few_lookups_judge_nothing(self):
        profiles = {"curl": {"asn": {"AS64500"}, "country": {"XX"}, "exe": set(), "hits": 50,
                             "domains": {"usual.example"}, "domain_hits": 3}}
        self.assertEqual(ProcessBaseline(profiles).judge(self.contact("x.elsewhere.example")), [])

    def test_an_allow_rule_silences_it(self):
        profiles = {"curl": {"asn": {"AS64500"}, "country": {"XX"}, "exe": set(), "hits": 50,
                             "domains": {"usual.example"}, "domain_hits": 50}}
        engine = DetectionEngine(RuleSet.parse("allow process curl"))
        engine.process_baseline = ProcessBaseline(profiles)
        point = self.contact("x.elsewhere.example")
        engine.observe([point])
        self.assertEqual(point["anomaly"], [])

    def test_forget_all_and_retention_cover_domains(self):
        store = SessionStore(self.db)
        store.open()
        store.record_contacts([self.contact("a.usual.example")])
        self.assertTrue(store.clear())
        self.assertEqual(store._db.execute("SELECT COUNT(*) FROM process_domains").fetchone()[0], 0)
        store.close()


class TestFrontEnds(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="blackice-dns-fe-")
        self.addCleanup(shutil.rmtree, self.tmp, True)

    def test_the_window_logs_and_records_a_tunnel(self):
        from blackice.ui.config import AppConfig
        from blackice.ui.mainwindow import MainWindow
        cfg = AppConfig(QtCore.QSettings(os.path.join(self.tmp, "c.ini"),
                                         QtCore.QSettings.Format.IniFormat))
        w = MainWindow(config=cfg, store=SessionStore(os.path.join(self.tmp, "h.db")))
        try:
            queries = [(n, 0, 1000.0 + i) for i, n in
                       enumerate(tunnel_names("t.example", DnsSignals.TUNNEL_MIN_NAMES))]
            with mock.patch.object(w.dns, "drain_queries", return_value=queries):
                w._ui_tick()
            self.assertIn("DNS TUNNEL-LIKE", w.dash.log.toPlainText())
            self.assertEqual([r["kind"] for r in w.findings.rows()], ["dns"])
        finally:
            w.close()
            w.deleteLater()
            # DeferredDelete is not delivered outside a running event loop, and
            # a QWebEnginePage that outlives its profile crashes the interpreter.
            _app.processEvents()
            _app.sendPostedEvents(None, QtCore.QEvent.Type.DeferredDelete)

    def test_watch_prints_dns_findings(self):
        queries = [(n, 0, time.time()) for n in
                   tunnel_names("t.example", DnsSignals.TUNNEL_MIN_NAMES)]

        class FakeDns:
            state = "live"

            def __init__(self, *_a, **_kw):
                self._q = list(queries)

            def drain_queries(self):
                out, self._q = self._q, []
                return out

        watchlist = os.path.join(self.tmp, "w.txt")
        open(watchlist, "w").close()
        args = build_arg_parser().parse_args(
            ["--watch", "--duration", "0.01", "--interval", "0", "--watchlist", watchlist])
        point = ConnPoint(ip="8.8.8.8", port=443, proto="tcp", lat=0, lon=0, label="",
                          ts=time.time())
        out = io.StringIO()
        with mock.patch.object(headless, "DnsMonitor", FakeDns), \
             mock.patch.object(headless.SocketScanner, "_scan_psutil",
                               return_value=([point], [], {})), \
             mock.patch("sys.stdout", new=out), mock.patch("sys.stderr", new=io.StringIO()):
            rc = headless.run_headless(args)
        self.assertEqual(rc, headless.EXIT_OK)  # reported, never an exit code
        self.assertIn("[~] DNS       DNS TUNNEL-LIKE", out.getvalue())
        self.assertIn("(e.g. ", out.getvalue())


if __name__ == "__main__":
    unittest.main()
