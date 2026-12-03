"""The detectors, wired together without Qt.

One DetectionEngine holds everything that judges traffic: the rules, the
history baselines, the beacon, upload, socket-health and DNS detectors, and
the findings registry. The window and the headless modes both feed it scans
and both read the same verdicts back, so a contact is judged identically
whether a person or a systemd unit is watching.

The engine writes history through a *sink*: any object with the
SessionStore write methods. Headless runs pass the store itself (writes
happen on the scan loop, which has nothing better to do); the window passes
a proxy onto its writer thread, so the UI never waits for a disk sync.
"""
import collections
import time
from typing import Dict, Iterable, List, Optional, Tuple

from blackice.core.detect import (BeaconDetector, DnsSignals, ParentageBaseline, ProcessBaseline,
                                  SocketHealthMonitor, UploadMonitor, shell_under_service,
                                  upload_to_new_destination)
from blackice.core.findings import FindingsRegistry, contact_findings, finding_key_label
from blackice.core.listeners import EXPOSURE_WORLD
from blackice.core.rules import RuleSet
from blackice.util.net import is_privateish


def contact_key(point: dict) -> str:
    """The contact table's dedupe key: proto:ip:port."""
    return f"{point.get('proto', '?')}:{point.get('ip', '?')}:{int(point.get('port', 0) or 0)}"


#: kinds about a process rather than an endpoint: announced once per
#: program, not once per socket it happens to own
_PROCESS_KINDS = ("integrity", "binary", "parentage")

#: what a contact carried last time that a later sighting may lack: the
#: process table is gone by the time a close event is read, and bytes arrive
#: on their own schedule
_STICKY = ("parent", "lineage", "domain", "host")


class DetectionEngine:
    """Rules, baselines, detectors and findings for a stream of scans.

    Without history it judges the watchlist, exposure, binary integrity,
    parentage shapes, beacons, socket health and DNS traffic. With a store
    attached it also records history and judges NEW, per-program habits
    (networks, countries, binaries, domains), new parents and uploads."""

    #: contacts remembered for sticky fields; least recently seen go first
    MAX_CONTACTS = 20000
    #: findings announced this run, remembered so each is said once
    MAX_ANNOUNCED = 50000

    def __init__(self, rules: Optional[RuleSet] = None):
        self.rules = rules if rules is not None else RuleSet()
        self.store = None
        self.sink = None
        #: addresses seen in earlier sessions; None while history is off
        self.baseline: Optional[set] = None
        self.process_baseline: Optional[ProcessBaseline] = None
        self.parentage_baseline: Optional[ParentageBaseline] = None
        self.beacons = BeaconDetector()
        self.uploads = UploadMonitor()
        self.health = SocketHealthMonitor()
        self.dns = DnsSignals()
        self.findings = FindingsRegistry()
        self._memory: "collections.OrderedDict[str, dict]" = collections.OrderedDict()
        self._bytes: Dict[str, Tuple[int, int]] = {}
        self._peer_seen: Dict[str, Tuple[int, int]] = {}
        self._proc_seen: Dict[str, Tuple[int, int]] = {}
        self._announced: "collections.OrderedDict[tuple, None]" = collections.OrderedDict()
        self._touched = 0.0

    # ---- history ----------------------------------------------------------

    @property
    def recording(self) -> bool:
        return self.store is not None and self.store.enabled and self.sink is not None

    def attach_store(self, store, sink=None) -> bool:
        """Open `store` and load what history has learned; writes go to
        `sink` (default: the store itself). False, with store.error, when it
        cannot be opened — the engine carries on without history."""
        if not store.open():
            return False
        self.store, self.sink = store, (sink if sink is not None else store)
        self.reload_history()
        # Earlier sessions' findings join this one's; everything is written
        # back so findings raised before history was switched on are kept too.
        self.findings.merge(store.load_findings())
        self.findings.mark_all_dirty()
        self.flush()
        return True

    def reload_history(self):
        """Re-read what history has learned — on attach, and after FORGET ALL
        emptied it, so nothing is judged against a deleted past."""
        if self.store is None or not self.store.enabled:
            return
        self.baseline = self.store.baseline
        self.process_baseline = ProcessBaseline(self.store.process_profiles())
        self.parentage_baseline = ParentageBaseline(self.store.parent_profiles())
        self.uploads = UploadMonitor(self.store.upload_profiles())

    def detach_store(self):
        """Stop recording and forget what history taught. The store itself
        is left for the caller to close (after draining a writer thread)."""
        self.flush()
        self.store = self.sink = None
        self.baseline = None
        self.process_baseline = None
        self.parentage_baseline = None
        self.uploads = UploadMonitor()

    def close(self):
        store = self.store
        self.detach_store()
        if store is not None:
            store.close()

    def learned_processes(self) -> int:
        """Programs with enough history to be judged against their habits."""
        if self.process_baseline is None:
            return 0
        return sum(1 for name in self.process_baseline.profiles
                   if self.process_baseline.knows(name))

    def flush(self, touch: bool = True):
        """Write changed findings and (at most once a minute) move the
        session's end marker forward."""
        if not self.recording:
            return
        rows = self.findings.take_dirty()
        if rows:
            self.sink.record_findings(rows)
        now = time.time()
        if touch and now - self._touched >= 60.0:
            self._touched = now
            self.sink.touch_session(now)

    def forget_findings(self):
        """History was emptied: the in-memory copy goes too, or the next
        flush would write it straight back."""
        self.findings.clear()
        self._announced.clear()

    # ---- judging ----------------------------------------------------------

    def is_new(self, ip: str) -> bool:
        """Never seen in an earlier session. Private, loopback and link-local
        addresses never are: the LAN would drown the signal."""
        ip = str(ip or "")
        return bool(self.baseline is not None and ip and ip not in self.baseline
                    and not is_privateish(ip))

    def judge(self, key: str, point: dict):
        """Everything the rules and detectors say about one contact, with the
        allow rules applied last so they cover every channel at once: the
        watchlist, the behavioural baseline and the beacon detector. The
        beacon detector keeps measuring underneath, so deleting the allow
        rule brings the report straight back. Sets new / allow / watch /
        anomaly / beacon on `point`; records nothing."""
        point["new"] = self.is_new(point.get("ip"))
        point["allow"] = self.rules.allowed(point)
        point["watch"] = self.rules.match(point)
        anomaly = self.process_baseline.judge(point) if self.process_baseline else []
        if self.parentage_baseline is not None:
            anomaly += self.parentage_baseline.judge(point)
        anomaly += shell_under_service(point.get("lineage"))
        # Reads NEW / NEW FOR, so it goes after the baselines have spoken.
        anomaly += upload_to_new_destination(dict(point, anomaly=anomaly))
        point["anomaly"] = self.rules.filter_observations(point, anomaly)
        point["beacon"] = None if point["allow"] else self.beacons.verdict(key)

    @staticmethod
    def observations(point: dict) -> List[str]:
        """The non-watchlist labels a judged contact carries."""
        labels = list(point.get("anomaly") or []) + list(point.get("exe_flags") or [])
        if point.get("beacon"):
            labels.append(BeaconDetector.describe(point["beacon"]))
        return labels

    def record(self, items: Iterable[dict]) -> List[dict]:
        """Record sightings in the registry. Each comes back with its
        severity, `fresh` (a finding the registry never had) and `announce`
        (first time this run — what a log should say once)."""
        out = []
        for item in items:
            row, fresh = self.findings.record(**item)
            if item["kind"] in _PROCESS_KINDS:
                detail = item.get("detail") or {}
                who = (detail.get("pid"), detail.get("executable") or item.get("process"))
                signature = (item["kind"], who, finding_key_label(item["label"]))
            else:
                signature = (item["kind"], item["subject"], finding_key_label(item["label"]))
            announce = signature not in self._announced
            self._announced[signature] = None
            self._announced.move_to_end(signature)
            while len(self._announced) > self.MAX_ANNOUNCED:
                self._announced.popitem(last=False)
            out.append(dict(item, severity=row["severity"], fresh=fresh, announce=announce))
        return out

    def record_contact(self, point: dict, labels: List[str],
                       kind: Optional[str] = None) -> List[dict]:
        """Record labels raised about one contact (a late hostname, an
        upload that grew) and return the sightings."""
        return self.record(contact_findings(point, labels, kind)) if labels else []

    def observe(self, points: List[dict]) -> List[dict]:
        """Judge one scan's contacts in place, record their findings and
        their history. Returns every sighting (see record())."""
        sightings: List[dict] = []
        for point in points:
            key = contact_key(point)
            # Count new socket lifetimes, never periodic refreshes of an open socket.
            if point.get("lifecycle", "opened") == "opened":
                self.beacons.observe(key, float(point.get("ts") or time.time()))
            memory = self._memory.get(key)
            if memory is not None:
                for field in _STICKY:
                    point[field] = point.get(field) or memory.get(field, "")
            if key in self._bytes:
                point["rx_bytes"], point["tx_bytes"] = self._bytes[key]
            else:
                point.setdefault("rx_bytes", 0)
                point.setdefault("tx_bytes", 0)
            self.judge(key, point)
            self._remember(key, point)
            sightings += self.record(contact_findings(point, point["watch"], "watchlist"))
            sightings += self.record(contact_findings(point, self.observations(point)))
        if self.recording and points:
            self.sink.record_contacts(points)
        return sightings

    def _remember(self, key: str, point: dict):
        self._memory[key] = {f: point.get(f) for f in _STICKY}
        self._memory.move_to_end(key)
        while len(self._memory) > self.MAX_CONTACTS:
            old, _ = self._memory.popitem(last=False)
            self._bytes.pop(old, None)

    # ---- other inputs -------------------------------------------------------

    def update_bytes(self, totals: Dict[str, Tuple[int, int]]):
        """Since-startup per-endpoint byte totals (from `ss`): remembered for
        judging, and the increments recorded to history. Idempotent for the
        same totals, so more than one caller may pass them on."""
        for key, (rx, tx) in (totals or {}).items():
            self._bytes[key] = (int(rx), int(tx))
        if len(self._bytes) > 2 * self.MAX_CONTACTS:
            # Sockets the sampler has dropped and no contact remembers.
            self._bytes = {k: v for k, v in self._bytes.items()
                           if k in totals or k in self._memory}
        deltas, self._peer_seen = _deltas(totals, self._peer_seen)
        if deltas and self.recording:
            self.sink.record_bytes(deltas)

    def record_lifecycles(self, rows: List[dict]):
        if rows and self.recording:
            self.sink.record_lifecycles(rows)

    def feed_proc_io(self, totals: Dict[str, Tuple[int, int]],
                     now: Optional[float] = None) -> List[dict]:
        """Per-program hourly uploads: recorded for the baseline and judged
        against it. Reported, not alarmed: a backup job is a big upload too."""
        deltas, self._proc_seen = _deltas(totals, self._proc_seen)
        if not deltas or not self.recording:
            return []
        now = time.time() if now is None else float(now)
        self.sink.record_process_bytes(deltas, now)
        items = []
        for finding in self.uploads.feed(deltas, now):
            if self.rules.allowed({"process": finding["process"]}):
                continue
            items.append({"kind": "upload", "subject": finding["process"],
                          "label": finding["label"], "process": finding["process"],
                          "detail": {"sent": finding["sent"], "usual": finding["usual"]}})
        return self.record(items)

    def feed_states(self, counts: Dict[str, int], now: Optional[float] = None) -> List[dict]:
        """The socket-state histogram. Fed every scan, frozen view or not:
        "climbing" is measured across samples."""
        return self.record({"kind": "health", "subject": "socket table", "label": message}
                           for message in self.health.feed(counts, now))

    def feed_listeners_opened(self, opened: List[dict]) -> List[dict]:
        """A sensitive port newly reachable from any interface."""
        items = []
        for listener in opened:
            if listener.get("exposure") != EXPOSURE_WORLD or not listener.get("note"):
                continue
            items.append({
                "kind": "exposure",
                "subject": f"{str(listener.get('proto', '')).upper()} "
                           f"{listener.get('ip')}:{listener.get('port')}",
                "label": f"{listener.get('note')} REACHABLE FROM ANY INTERFACE",
                "process": str(listener.get("process") or ""),
                "detail": {"pid": listener.get("pid"), "proto": listener.get("proto")}})
        return self.record(items)

    def feed_dns(self, queries: Iterable[Tuple[str, int, float]]) -> List[dict]:
        """Resolver traffic (name, rcode, ts): tunnel-like names and NXDOMAIN
        bursts. An allow rule for the name's domain silences it."""
        items = []
        for name, rcode, ts in queries or ():
            for signal in self.dns.feed(name, rcode, ts):
                subject = signal["subject"]
                if subject != "resolver" and self.rules.allowed(
                        {"host": subject, "domain": subject}):
                    continue
                items.append({"kind": "dns", "subject": subject, "label": signal["label"],
                              "detail": {"examples": signal.get("examples", [])}, "ts": ts})
        return self.record(items)


def _deltas(totals, seen):
    """Since-startup totals -> (increments since the last call, new totals)."""
    deltas = {}
    for key, (rx, tx) in (totals or {}).items():
        prev_rx, prev_tx = seen.get(key, (0, 0))
        d_rx, d_tx = max(0, int(rx) - prev_rx), max(0, int(tx) - prev_tx)
        if d_rx or d_tx:
            deltas[key] = (d_rx, d_tx)
    return deltas, {k: (int(rx), int(tx)) for k, (rx, tx) in (totals or {}).items()}
