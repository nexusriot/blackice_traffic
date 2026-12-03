"""Findings: everything the detectors said, kept until somebody has looked.

The event log scrolls and the alert banner counts from zero on every start,
so a watchlist hit at 03:00 or a binary running out of /tmp while the
window was minimised was easy to miss and impossible to come back to. A
finding is one thing worth a look — *this* rule hit by *this* endpoint,
*this* program started by a shell under nginx — deduplicated, counted, and
left open until the user acknowledges it.

States:
  open     — not looked at yet; counts toward the tray pip and the tab badge
  acked    — looked at; recurrences still update count and last seen,
             but do not reopen it (a chatty watchlist hit stays quiet)
  snoozed  — hidden until `snooze_until`; then it reopens if it happened
             again while snoozed, and settles to acked if it did not

Kept in memory always (no history needed to see this session's findings);
written to the history database only while HISTORY is on, like everything
else this app records.
"""
import re
import time
from typing import Dict, Iterable, List, Optional, Tuple

OPEN, ACKED, SNOOZED = "open", "acked", "snoozed"
STATES = (OPEN, ACKED, SNOOZED)

ALERT, WARN, INFO = "alert", "warn", "info"
SEVERITY_RANK = {ALERT: 0, WARN: 1, INFO: 2}

#: kind -> severity. Alerts are what the user asked to be told about
#: (their watchlist) or a change in this host's exposure; warnings are
#: shapes that are suspicious on any machine; info is a measurement.
KINDS = {
    "watchlist": ALERT,
    "exposure": ALERT,
    "integrity": WARN,
    "binary": WARN,
    "parentage": WARN,
    "behaviour": INFO,
    "beacon": INFO,
    "upload": INFO,
    "health": INFO,
    "dns": INFO,
}

#: kinds an allow rule can silence — the same line RuleSet.suppressible draws
ALLOWABLE = ("watchlist", "behaviour", "beacon", "upload", "dns")

DAY = 86400.0

#: findings with a fixed shape and a varying number: dedupe on the shape
_KEY_PATTERNS = (
    (re.compile(r"^(BEACON)\b"), r"\1"),
    (re.compile(r"^(UPLOAD TO NEW DESTINATION)\b"), r"\1"),
    (re.compile(r"^UPLOAD .* FROM (\S+)"), r"UPLOAD/h \1"),
    (re.compile(r"^\d+ sockets in (\S+) and climbing"), r"\1 climbing"),
    (re.compile(r"^(DNS TUNNEL-LIKE) \d+ .* under (\S+)"), r"\1 \2"),
    (re.compile(r"^(DNS NXDOMAIN BURST)\b"), r"\1"),
)


def finding_key_label(label: str) -> str:
    """The part of a label that identifies the finding, minus its numbers."""
    label = str(label or "").strip()
    for pattern, replacement in _KEY_PATTERNS:
        match = pattern.search(label)
        if match:
            return match.expand(replacement)
    return label


def classify(label: str) -> str:
    """Kind of a behavioural label produced by the detectors."""
    text = str(label or "")
    if text.startswith("EXE "):
        return "integrity"
    if "NEW BINARY FOR" in text:
        return "binary"
    if text.startswith("SHELL UNDER") or text.startswith("NEW PARENT"):
        return "parentage"
    if text.startswith("UPLOAD"):
        return "upload"
    if text.startswith("BEACON"):
        return "beacon"
    if "climbing" in text:
        return "health"
    if text.startswith("DNS "):
        return "dns"
    return "behaviour"


def severity_of(kind: str, label: str = "") -> str:
    if kind == "parentage" and str(label).startswith("NEW PARENT"):
        return INFO  # a new parent is learned habit, not a shape
    if kind == "dns" and str(label).startswith("DNS TUNNEL"):
        return WARN  # data encoded into names is a shape, not a measurement
    return KINDS.get(kind, INFO)


def make_key(kind: str, subject: str, label: str) -> str:
    return f"{kind}|{subject}|{finding_key_label(label)}"


class FindingsRegistry:
    """Deduplicated findings and their review state. Pure data, no Qt."""

    MAX_FINDINGS = 5000

    def __init__(self):
        self._rows: Dict[str, dict] = {}
        #: keys changed since the last take_dirty() — what the store must write
        self._dirty: set = set()
        #: keys written to the store this session: the database's count for
        #: these already includes this session's sightings
        self._persisted: set = set()

    def __len__(self) -> int:
        return len(self._rows)

    def get(self, key: str) -> Optional[dict]:
        return self._rows.get(key)

    def rows(self, include_reviewed: bool = True) -> List[dict]:
        """Most urgent first: open before reviewed, then severity, then recency."""
        rows = [r for r in self._rows.values() if include_reviewed or r["state"] == OPEN]
        return sorted(rows, key=lambda r: (r["state"] != OPEN, SEVERITY_RANK.get(r["severity"], 9),
                                           -r["last_seen"]))

    def counts(self) -> Dict[str, int]:
        out = {"open": 0, "acked": 0, "snoozed": 0, ALERT: 0, WARN: 0, INFO: 0}
        for row in self._rows.values():
            out[row["state"]] += 1
            if row["state"] == OPEN:
                out[row["severity"]] += 1
        return out

    def needs_attention(self) -> bool:
        """An open alert or warning — what lights the tray pip."""
        return any(r["state"] == OPEN and r["severity"] in (ALERT, WARN)
                   for r in self._rows.values())

    # ---- recording -------------------------------------------------------

    def record(self, kind: str, subject: str, label: str, process: str = "",
               detail: Optional[dict] = None, ts: Optional[float] = None) -> Tuple[dict, bool]:
        """Add one sighting. Returns (row, fresh): fresh is True for a finding
        never seen before, i.e. one that just became open."""
        ts = time.time() if ts is None else float(ts)
        key = make_key(kind, subject, label)
        row = self._rows.get(key)
        fresh = row is None
        if fresh:
            row = self._rows[key] = {
                "key": key, "kind": kind, "severity": severity_of(kind, label),
                "subject": str(subject), "label": str(label), "process": str(process or ""),
                "first_seen": ts, "last_seen": ts, "count": 1, "state": OPEN,
                "changed": ts, "snooze_until": 0.0, "detail": dict(detail or {}),
            }
            self._evict()
        else:
            row["count"] += 1
            row["last_seen"] = max(row["last_seen"], ts)
            row["label"] = str(label)  # the latest wording (period, bytes) wins
            if process:
                row["process"] = str(process)
            if detail:
                row["detail"].update(detail)
        self._dirty.add(key)
        return row, fresh

    def _evict(self):
        """Over the cap, forget reviewed findings first, oldest first; open
        ones go only when there is nothing else left to drop."""
        overflow = len(self._rows) - self.MAX_FINDINGS
        if overflow <= 0:
            return
        order = sorted(self._rows.values(),
                       key=lambda r: (r["state"] == OPEN, r["last_seen"]))
        for row in order[:overflow]:
            del self._rows[row["key"]]
            self._dirty.discard(row["key"])

    # ---- review ------------------------------------------------------------

    def _set(self, keys: Iterable[str], state: str, now: Optional[float], until: float = 0.0) -> int:
        now = time.time() if now is None else float(now)
        changed = 0
        for key in keys:
            row = self._rows.get(key)
            if row is None:
                continue
            row.update(state=state, changed=now, snooze_until=until)
            self._dirty.add(key)
            changed += 1
        return changed

    def acknowledge(self, keys: Iterable[str], now: Optional[float] = None) -> int:
        return self._set(keys, ACKED, now)

    def reopen(self, keys: Iterable[str], now: Optional[float] = None) -> int:
        return self._set(keys, OPEN, now)

    def snooze(self, keys: Iterable[str], seconds: float = DAY, now: Optional[float] = None) -> int:
        now = time.time() if now is None else float(now)
        return self._set(keys, SNOOZED, now, until=now + float(seconds))

    def expire_snoozes(self, now: Optional[float] = None) -> List[str]:
        """Wake findings whose snooze ran out. One that happened again while
        snoozed is open again; one that stayed quiet is simply acknowledged —
        reopening something that never recurred would be noise."""
        now = time.time() if now is None else float(now)
        woke = []
        for row in self._rows.values():
            if row["state"] != SNOOZED or row["snooze_until"] > now:
                continue
            recurred = row["last_seen"] > row["changed"]
            row.update(state=OPEN if recurred else ACKED, changed=now, snooze_until=0.0)
            self._dirty.add(row["key"])
            woke.append(row["key"])
        return woke

    # ---- persistence -------------------------------------------------------

    def take_dirty(self) -> List[dict]:
        """Rows changed since the last call (copies), for the store writer."""
        rows = [dict(self._rows[k], detail=dict(self._rows[k]["detail"]))
                for k in self._dirty if k in self._rows]
        self._persisted.update(r["key"] for r in rows)
        self._dirty.clear()
        return rows

    def mark_all_dirty(self):
        self._dirty.update(self._rows)

    def merge(self, stored: Iterable[dict]):
        """Fold findings from the database into this session's.

        Called when history is switched on: findings raised before that are
        kept, earlier sessions' are added, and where both know the same
        finding the counts add up and the more recent review decision wins."""
        for old in stored or ():
            key = old.get("key")
            if not key or old.get("state") not in STATES:
                continue
            row = self._rows.get(key)
            if row is None:
                self._rows[key] = dict(old, detail=dict(old.get("detail") or {}))
                continue
            if key in self._persisted:
                # Written earlier this session (history toggled off and on):
                # the stored count is a copy of ours, not more sightings.
                row["count"] = max(row["count"], int(old.get("count") or 0))
            else:
                row["count"] += int(old.get("count") or 0)
            row["first_seen"] = min(row["first_seen"], float(old.get("first_seen") or row["first_seen"]))
            row["last_seen"] = max(row["last_seen"], float(old.get("last_seen") or 0.0))
            if float(old.get("changed") or 0.0) > row["changed"]:
                row.update(state=old["state"], changed=float(old["changed"]),
                           snooze_until=float(old.get("snooze_until") or 0.0))
        self._evict()

    def clear(self):
        self._rows.clear()
        self._dirty.clear()
        self._persisted.clear()


#: the keys FindingsRegistry.record() takes; anything else on a sighting
#: (severity, fresh, announce) is the engine's annotation
RECORD_FIELDS = ("kind", "subject", "label", "process", "detail", "ts")


def as_record(sighting: dict) -> dict:
    """A sighting reduced to record() arguments."""
    return {k: sighting[k] for k in RECORD_FIELDS if k in sighting}


def contact_findings(point: dict, labels: Iterable[str], kind: Optional[str] = None,
                     ts: Optional[float] = None) -> List[dict]:
    """record() arguments for labels raised about one contact."""
    subject = f"{point.get('ip', '?')}:{point.get('port', '?')}"
    detail = {k: point.get(k) for k in ("ip", "port", "proto", "asn", "country", "location",
                                        "host", "domain", "pid", "executable", "lineage")
              if point.get(k) not in (None, "", [])}
    out = []
    for label in labels:
        out.append({"kind": kind or classify(label), "subject": subject, "label": str(label),
                    "process": str(point.get("process", "") or ""), "detail": detail,
                    "ts": float(point.get("ts") or ts or time.time())})
    return out
