"""GeoIP and ASN through the real geoip2 reader, against a synthetic database.

Everything else in the suite mocks the reader. These open a genuine .mmdb
written by tests/mmdb_writer.py, so the record shapes, the IPv4-in-IPv6 tree
walk and the City/ASN type checks are the real ones. Skipped when geoip2 is
not installed (it is optional at runtime)."""
import collections
import io
import json
import os
import shutil
import sys
import tempfile
import unittest
from unittest import mock

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ.setdefault("BLACKICE_NO_MONITORS", "1")  # no live ss -E / resolvectl in unit tests
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)

from PyQt6 import QtWidgets  # noqa: E402

from blackice.core.sensors import geo  # noqa: E402
from mmdb_writer import MMDBWriter, asn_record, city_record, write_fixture  # noqa: E402

_app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([sys.argv[0]])

requires_geoip2 = unittest.skipUnless(geo.HAVE_GEOIP, "geoip2 not installed")

Addr = collections.namedtuple("Addr", "ip port")
Conn = collections.namedtuple("Conn", "fd family type laddr raddr status pid")


def conn(ip, port=443):
    return Conn(1, 2, 1, Addr("192.168.1.2", 50000), Addr(ip, port), "ESTABLISHED", None)


class GeoCase(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.mkdtemp(prefix="blackice-geo-")
        cls.city, cls.asn = write_fixture(os.path.join(cls.tmp, "city.mmdb"),
                                          os.path.join(cls.tmp, "asn.mmdb"))

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmp, ignore_errors=True)

    def setUp(self):
        geo.close_databases()
        env = {"GEOIP_DB": self.city, "ASN_DB": self.asn}
        with mock.patch.dict(os.environ, env):
            geo.init_geoip()
            geo.init_asn()
        self.addCleanup(geo.close_databases)


@requires_geoip2
class TestLookups(GeoCase):
    def test_the_databases_load_from_the_environment(self):
        self.assertIsNotNone(geo._geoip_reader)
        self.assertTrue(geo.HAVE_ASN)

    def test_city_label_country_and_coordinates(self):
        lat, lon, label, country = geo.geo_lookup("8.8.4.4")
        self.assertEqual(country, "US")
        self.assertAlmostEqual(lat, 37.386)
        self.assertAlmostEqual(lon, -122.084)
        self.assertEqual(label, "Mountain View Mountain View Region US")

    def test_ipv6_and_mapped_ipv4(self):
        self.assertEqual(geo.geo_lookup("2001:4860::8888")[3], "US")
        self.assertEqual(geo.geo_lookup("::ffff:1.1.1.1")[3], "AU")

    def test_asn_string(self):
        self.assertEqual(geo.asn_lookup("77.88.8.8"), "AS13238 YANDEX")
        self.assertEqual(geo.asn_lookup("45.90.29.1"), "AS34939 NEXTDNS")

    def test_an_address_outside_the_database(self):
        self.assertEqual(geo.geo_lookup("9.9.9.9"), (None, None, "GeoIP unavailable", ""))
        self.assertEqual(geo.asn_lookup("9.9.9.9"), "")

    def test_private_addresses_never_reach_the_reader(self):
        with mock.patch.object(geo._geoip_reader, "city") as city:
            self.assertTrue(geo.geo_lookup("192.168.1.1")[2].startswith("LOCAL"))
        city.assert_not_called()

    def test_a_city_database_is_not_accepted_as_an_asn_database(self):
        geo.close_databases()
        with mock.patch.dict(os.environ, {"ASN_DB": self.city}):
            geo.init_asn()
        self.assertEqual(geo.asn_lookup("8.8.4.4"), "")

    def test_records_without_a_city_or_coordinates(self):
        sparse = MMDBWriter("GeoLite2-City")
        sparse.insert("5.5.5.0/24", {"country": {"iso_code": "FR", "names": {"en": "France"}}})
        path = sparse.write(os.path.join(self.tmp, "sparse.mmdb"))
        geo.close_databases()
        with mock.patch.dict(os.environ, {"GEOIP_DB": path}):
            geo.init_geoip()
        self.assertEqual(geo.geo_lookup("5.5.5.5"), (None, None, "FR", "FR"))


@requires_geoip2
class TestThroughTheScanner(GeoCase):
    def scan(self, *ips):
        from blackice.core.sensors.scanner import SocketScanner
        scanner = SocketScanner()
        with mock.patch("psutil.net_connections", return_value=[conn(ip) for ip in ips]):
            points, _l, _s = scanner.scan()
        return {p.ip: p for p in points}

    def test_contacts_carry_geo_and_asn(self):
        points = self.scan("8.8.4.4", "77.88.8.8", "9.9.9.9")
        self.assertEqual((points["8.8.4.4"].country, points["8.8.4.4"].asn), ("US", "AS15169 GOOGLE"))
        self.assertAlmostEqual(points["77.88.8.8"].lat, 55.755)
        self.assertEqual(points["9.9.9.9"].location, "GeoIP unavailable")
        self.assertEqual(points["9.9.9.9"].lat, 0.0)

    def test_country_and_asn_rules_fire_on_real_lookups(self):
        from blackice.core.rules import RuleSet
        rules = RuleSet.parse("country RU RU-ROUTE\nasn AS15169 GOOG\n")
        points = self.scan("8.8.4.4", "77.88.8.8", "1.1.1.1")
        self.assertEqual(rules.match(points["77.88.8.8"].__dict__), ["RU-ROUTE"])
        self.assertEqual(rules.match(points["8.8.4.4"].__dict__), ["GOOG"])
        self.assertEqual(rules.match(points["1.1.1.1"].__dict__), [])

    def test_the_process_baseline_judges_real_asns(self):
        from blackice.core.detect import ProcessBaseline
        baseline = ProcessBaseline({"curl": {"asn": {"AS15169"}, "country": {"US"},
                                             "exe": set(), "hits": 50}})
        point = dict(self.scan("77.88.8.8")["77.88.8.8"].__dict__, process="curl")
        self.assertEqual(baseline.judge(point), ["AS13238 NEW FOR curl", "RU NEW FOR curl"])

    def test_headless_json_and_watch_exit_code(self):
        from blackice.cli import main as bmain
        from blackice.cli.headless import EXIT_WATCHLIST, run_headless
        wl = os.path.join(self.tmp, "wl.txt")
        with open(wl, "w") as f:
            f.write("country RU RU-ROUTE\n")
        args = bmain.build_arg_parser().parse_args(
            ["--json", "--watch", "--duration", "0.01", "--interval", "0", "--watchlist", wl])
        out, err = io.StringIO(), io.StringIO()
        with mock.patch("psutil.net_connections", return_value=[conn("77.88.8.8")]), \
             mock.patch("blackice.core.sensors.proctraffic.ProcTrafficSampler.available", return_value=False), \
             mock.patch("sys.stdout", new=out), mock.patch("sys.stderr", new=err):
            rc = run_headless(args)
        self.assertEqual(rc, EXIT_WATCHLIST)
        record = json.loads(out.getvalue().splitlines()[0])
        contact = record["contacts"][0]
        self.assertEqual((contact["country"], contact["asn"]), ("RU", "AS13238 YANDEX"))
        self.assertEqual(record["flagged"][0]["flags"], ["RU-ROUTE"])


@requires_geoip2
class TestThroughTheUi(GeoCase):
    def points(self):
        from blackice.core.sensors.scanner import SocketScanner
        with mock.patch("psutil.net_connections",
                        return_value=[conn("8.8.4.4"), conn("77.88.8.8"), conn("1.1.1.1")]):
            pts, _l, _s = SocketScanner().scan()
        return [p.__dict__ for p in pts]

    def test_map_rollups_and_country_drilldown(self):
        from blackice.ui.contacts_tab import ConnectionsTab
        from blackice.ui.map_tab import WorldMapWidget
        from blackice.ui.stats_tab import StatsTab
        points = self.points()
        tab, stats, world = ConnectionsTab(), StatsTab(), WorldMapWidget()
        tab.resolve_hosts = False
        tab.add_points(points)
        world.set_points(points)  # what MapTab.push_points hands the native map
        self.assertEqual(world.point_count(), 3)
        self.assertEqual(len(world.clusters()), 3)  # three ASNs, three clusters
        stats.set_rollups(tab.points())
        self.assertEqual(dict(tab.rollup("country")), {"US": 1, "RU": 1, "AU": 1})
        self.assertEqual(len(tab.rollup("asn")), 3)
        tab.filter_to("RU", tab.C_LOCATION, whole_word=True)
        self.assertEqual(tab.proxy.rowCount(), 1)
        for w in (tab, stats, world):
            w.deleteLater()

    def test_replay_has_real_coordinates(self):
        from blackice.core.store import SessionStore
        from blackice.core.timeline import replay_frame
        store = SessionStore(os.path.join(self.tmp, "h.db"))
        store.open()
        rows = [dict(p, connection_id=f"c{i}", first_seen=100.0, last_seen=200.0,
                     closed_at=200.0, lifecycle="closed")
                for i, p in enumerate(self.points())]
        store.record_lifecycles(rows, now=200.0)
        frame = replay_frame(store.lifecycles_between(0, 300), 150.0)
        store.close()
        self.assertEqual({p["country"] for p in frame}, {"US", "RU", "AU"})


if __name__ == "__main__":
    unittest.main()
