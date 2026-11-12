"""Individual socket lifetimes across scans."""
import collections
import uuid
from typing import List




class ConnectionLifecycleTracker:
    """Observed socket lifetimes; polling cannot see activity between scans."""

    def __init__(self):
        self.active = {}
        self.primed = False
        self.continuous = True

    def update(self, sockets: List[dict], now: float) -> List[dict]:
        current, rows = {}, []
        owners = collections.defaultdict(list)
        for old in self.active:
            owners[old[:5]].append(old)
        for point in sockets:
            key = tuple(point.get(k) for k in (
                "proto", "local_ip", "local_port", "ip", "port", "pid",
                "process_started", "executable"))
            if key in current:
                continue
            previous = self.active.get(key)
            # A change in visibility is not evidence of a reconnect. Keep a
            # separate history row, but do not feed uncertain opens to beacons.
            uncertain_owner = any(
                any(not old[i] or not key[i] for i in (5, 6))
                for old in owners[key[:5]]) if previous is None else False
            row = dict(point)
            row.update(connection_id=previous["connection_id"] if previous else uuid.uuid4().hex,
                       first_seen=previous["first_seen"] if previous else now,
                       last_seen=now, hits=previous["hits"] + 1 if previous else 1,
                       lifecycle="ongoing" if previous else (
                           "opened" if self.primed and self.continuous and not uncertain_owner else "existing"),
                       closed_at=None)
            current[key] = row
            rows.append(dict(row))
        for key, previous in self.active.items():
            if key not in current:
                row = dict(previous)
                row.update(lifecycle="closed", closed_at=now)
                rows.append(row)
        self.active = current
        self.primed = self.continuous = True
        return rows
