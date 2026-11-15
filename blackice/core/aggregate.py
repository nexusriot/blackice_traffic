"""Contact aggregation and export for headless runs."""
import csv
import json
import time
from typing import Dict, List, Optional


from blackice.core.detect import shell_under_service
from blackice.core.rules import RuleSet
from blackice.core.util import csv_safe, port_service


CONTACT_FIELDS = ["first_seen", "last_seen", "proto", "state", "ip", "host",
                  "port", "service", "location", "country", "process", "asn",
                  "domain", "lineage", "hits", "flags"]


class ContactAggregator:
    """The contact table without a table: same dedupe key, same hit counting
    and the same watchlist flags, so the headless export and the GUI agree."""

    def __init__(self, rules: Optional[RuleSet] = None):
        self.rules = rules if rules is not None else RuleSet()
        self._rows: Dict[str, dict] = {}

    def __len__(self) -> int:
        return len(self._rows)

    def add(self, points: List[dict]):
        for p in points:
            ip = str(p.get("ip", ""))
            port = int(p.get("port", 0))
            proto = str(p.get("proto", ""))
            key = f"{proto}:{ip}:{port}"
            ts = float(p.get("ts", time.time()))
            row = self._rows.get(key)
            if row is None:
                row = {
                    "first_seen": ts, "last_seen": ts, "proto": proto,
                    "state": p.get("state", ""), "ip": ip, "host": p.get("host", ""),
                    "port": port, "service": port_service(port),
                    "location": p.get("location", ""), "country": p.get("country", ""),
                    "process": p.get("process", ""), "asn": p.get("asn", ""),
                    "hits": 1, "exe_flags": [], "observations": [],
                    "lineage": p.get("lineage", ""), "domain": p.get("domain", ""),
                }
                self._rows[key] = row
            else:
                row["last_seen"] = ts
                row["hits"] += 1
                for field in ("state", "host", "location", "country", "process", "asn",
                              "lineage", "domain"):
                    if p.get(field):
                        row[field] = p[field]
            # Sticky: a binary seen running from /tmp once stays reported
            # even if a later sighting comes from a well-behaved owner.
            for flag in p.get("exe_flags") or []:
                if flag not in row["exe_flags"]:
                    row["exe_flags"].append(flag)
            # `alerts` is what deserves attention; `flags` is the export column,
            # which also says which allow rule silenced a row, so a reader can
            # tell "nothing matched" from "matched, and that is fine".
            for label in shell_under_service(p.get("lineage")):
                if label not in row["observations"]:
                    row["observations"].append(label)
            row["alerts"] = (self.rules.match(row)
                             + [f"✗{f}" for f in row["exe_flags"]]
                             + [f"⚠{o}" for o in row["observations"]])
            row["flags"] = " ".join(row["alerts"]
                                    + [f"✓{a}" for a in self.rules.allowed(row)])

    def rows(self) -> List[dict]:
        return sorted(self._rows.values(), key=lambda r: (-r["hits"], r["ip"]))


def write_contacts_csv(path: str, rows: List[dict]):
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(CONTACT_FIELDS)
        for row in rows:
            w.writerow([csv_safe(row.get(k, "")) for k in CONTACT_FIELDS])


def write_contacts_json(path: str, rows: List[dict]):
    with open(path, "w", encoding="utf-8") as f:
        json.dump(rows, f, indent=2, sort_keys=True)
