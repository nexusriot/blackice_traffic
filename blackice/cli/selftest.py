"""--selftest."""
import collections
import os
import shutil
import tempfile
import time
from typing import List, Optional, Tuple


from blackice.core.sensors import geo
from blackice import APP_NAME, APP_VERSION
from blackice.core.detect import EXE_FLAG_DELETED, EXE_FLAG_MEMFD, executable_flags, read_exe_link
from blackice.core.sensors.geo import WorldOutline, init_asn, init_geoip
from blackice.core.rules import RuleSet, WATCHLIST_TEMPLATE
from blackice.core.sensors.scanner import SocketScanner
from blackice.core.store import SessionStore
from blackice.core.bandwidth import build_snapshot
from blackice.core.listeners import EXPOSURE_LOCAL, EXPOSURE_WORLD, exposure_class
from blackice.util.fmt import human_bps, human_bytes
from blackice.util.net import is_loopback_ip, is_virtual_nic, normalize_ip


def run_selftest() -> int:
    """Check the pieces that have no visible failure mode until they are
    needed — a missing world outline, an unwritable history database, a
    watchlist the parser silently drops."""
    # ok is True/False, or None for "skipped": an optional component that is
    # simply not installed is not a failure, and a self-test that goes red on
    # a clean checkout is a self-test nobody runs.
    results: List[Tuple[str, Optional[bool], str]] = []

    def check(name: str, fn):
        try:
            ok, detail = fn()
        except Exception as e:  # a self-test must report, never traceback
            ok, detail = False, f"{type(e).__name__}: {e}"
        results.append((name, ok if ok is None else bool(ok), detail))

    def _units():
        return (human_bps(1500) == "1.5 Kb/s" and human_bytes(2048) == "2.0 KB",
                f"{human_bps(1500)} / {human_bytes(2048)}")

    def _addresses():
        ok = (normalize_ip("::ffff:8.8.8.8") == "8.8.8.8"
              and is_loopback_ip("127.0.0.1")
              and exposure_class("0.0.0.0") == EXPOSURE_WORLD
              and exposure_class("127.0.0.1") == EXPOSURE_LOCAL
              and is_virtual_nic("docker0") and not is_virtual_nic("eth0"))
        return ok, "normalize/loopback/exposure/virtual-nic"

    def _outline():
        outline = WorldOutline.load()
        return len(outline) > 0, f"{len(outline)} rings, {outline.point_count} points"

    def _rules():
        rs = RuleSet.parse(WATCHLIST_TEMPLATE + "\ncidr 203.0.113.0/24 TEST\nport 22 SSH\n")
        hit = rs.match({"ip": "203.0.113.9", "port": 443})
        return (len(rs) == 2 and not rs.errors and hit == ["TEST"],
                f"{len(rs)} rules, {len(rs.errors)} errors")

    def _store():
        tmp = tempfile.mkdtemp(prefix="blackice-selftest-")
        try:
            store = SessionStore(os.path.join(tmp, "history.db"))
            if not store.open():
                return False, store.error
            store.record_contacts([{"ip": "203.0.113.5", "port": 443, "proto": "tcp",
                                    "ts": time.time(), "location": "Somewhere XX"}])
            store.record_sample(time.time(), 100.0, 50.0)
            contacts, samples = store.counts()
            store.close()
            return contacts == 1 and samples == 1, f"{contacts} contacts, {samples} samples"
        finally:
            shutil.rmtree(tmp, ignore_errors=True)

    def _integrity():
        own = read_exe_link(os.getpid())
        never = lambda _p: False  # noqa: E731
        ok = (executable_flags("/memfd:x (deleted)") == [EXE_FLAG_MEMFD]
              and executable_flags("/opt/x (deleted)", exists=never) == [EXE_FLAG_DELETED]
              and executable_flags("/dev/shm/x", ismount=never) == ["EXE IN /dev/shm"]
              and executable_flags("/usr/bin/x") == [])
        if not own:
            return (None if ok else False), "/proc/<pid>/exe unreadable — binary flags stay empty"
        return ok, f"own binary {own} → {executable_flags(own) or 'clean'}"

    def _snapshot():
        counters = collections.namedtuple(
            "c", "bytes_recv bytes_sent packets_recv packets_sent")
        prev = {"eth0": counters(0, 0, 0, 0), "docker0": counters(0, 0, 0, 0)}
        now = {"eth0": counters(1000, 500, 4, 2), "docker0": counters(1000, 500, 4, 2)}
        full = build_snapshot(prev, now, 1.0)["_totals"]["rx_bps"]
        trimmed = build_snapshot(prev, now, 1.0, hide_virtual=True)["_totals"]["rx_bps"]
        return full == 16000.0 and trimmed == 8000.0, f"{full:.0f} vs {trimmed:.0f} b/s"

    def _scan():
        scanner = SocketScanner()
        points, listeners, states = scanner._scan_psutil()
        return True, (f"{len(points)} contacts, {len(listeners)} listeners, "
                      f"{sum(states.values())} sockets")

    def _geoip():
        init_geoip()
        init_asn()
        if not geo.HAVE_GEOIP:
            return None, "geoip2 not installed — locations stay empty"
        if geo._geoip_reader is None:
            return None, "no GeoLite2-City.mmdb found — locations stay empty"
        return True, "city db loaded" + (", asn db loaded" if geo.HAVE_ASN else ", no asn db")

    check("units", _units)
    check("addresses", _addresses)
    check("world outline", _outline)
    check("watchlist rules", _rules)
    check("history store", _store)
    check("exe integrity", _integrity)
    check("snapshot math", _snapshot)
    check("socket scan", _scan)
    check("geoip", _geoip)

    print(f"{APP_NAME} v{APP_VERSION} self-test")
    for name, ok, detail in results:
        mark = "SKIP" if ok is None else ("OK  " if ok else "FAIL")
        print(f"  [{mark}] {name:<16} {detail}")
    failed = [n for n, ok, _ in results if ok is False]
    skipped = [n for n, ok, _ in results if ok is None]
    ran = len(results) - len(skipped)
    print(f"  {ran - len(failed)}/{ran} checks passed"
          + (f", {len(skipped)} skipped" if skipped else ""))
    return 1 if failed else 0
