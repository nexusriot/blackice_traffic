"""The socket-table scanner, free of Qt."""
import socket
import time
import uuid
from typing import Dict, List, Optional, Tuple

import psutil

from blackice.core.detect import LINEAGE_DEPTH, LINEAGE_SEP, executable_flags, read_exe_link
from blackice.core.sensors.geo import GeoCache
from blackice.core.sensors.lifecycle import ConnectionLifecycleTracker
from blackice.core.model import ConnPoint, ListenPoint
from blackice.core.sensors.proctraffic import ProcTrafficSampler, is_elevated
from blackice.core.sensors.rdns import RDnsCache
from blackice.core.listeners import exposure_class, listener_risk
from blackice.util.net import is_loopback_ip, is_privateish, normalize_ip


class SocketScanner:
    """One pass over the kernel socket table, with no Qt and no thread.

    The GUI wraps this in ConnScanner (a QThread with signals); --headless,
    --watch and the self-test drive it directly, so they need neither a
    display nor PyQt6. Cooperative __init__ so a QObject subclass can sit in
    front of it in the MRO."""

    def __init__(self, interval=3.0, rdns: Optional[RDnsCache] = None,
                 proc_io: Optional[ProcTrafficSampler] = None, **kwargs):
        super().__init__(**kwargs)
        self.interval = interval
        self._seen: Dict[str, float] = {}
        # Read-only here: the resolver thread fills it, the scanner only
        # stamps whatever name is already known onto a fresh contact.
        self.rdns = rdns if rdns is not None else RDnsCache()
        #: DomainCache filled by a DnsMonitor, when one runs
        self.domains = None
        # Cleared at the start of every scan: a pid can be reused.
        self._pid_names: Dict[int, str] = {}
        self.proc_io = proc_io if proc_io is not None else ProcTrafficSampler()
        self.scan_stats: Dict[str, int] = {}
        self.scan_error = ""
        self.lifecycle_tracker = ConnectionLifecycleTracker()
        self.lifecycle_rows = []
        self._identities = {}
        self._processes = {}
        self._exe_flag_cache: Dict[int, List[str]] = {}
        self._geo_cache = GeoCache()
        #: SocketEventMonitor feeding sockets that lived between two scans
        self.events = None
        self._owners: Dict[tuple, int] = {}
        #: build process_table on every scan (the PROCS tab wants it; a
        #: headless run does not pay for the ancestry walk unless asked)
        self.collect_processes = False
        #: {pid: {...}} for every socket owner and its ancestors, last scan
        self.process_table: Dict[int, dict] = {}

    def on_event(self, message: str):
        """Hook for log lines. The GUI scanner turns them into a signal."""

    def scan(self) -> Tuple[List[ConnPoint], List[ListenPoint], Dict[str, int]]:
        return self._scan_psutil()

    def _normalize_ip(self, ip: str) -> str:
        return normalize_ip(ip)

    def _is_privateish(self, ip: str) -> bool:
        return is_privateish(ip)

    def _geo_lookup(self, ip: str) -> Tuple[Optional[float], Optional[float], str, str]:
        """(lat, lon, label, country), memoised: a busy host re-sees the
        same few hundred endpoints every scan, and each miss is a B-tree
        walk through a 60 MB database."""
        return self._geo_cache.geo(normalize_ip(ip))

    def _asn_lookup(self, ip: str) -> str:
        return self._geo_cache.asn(normalize_ip(ip))

    def _process_object(self, pid):
        if pid not in self._processes:
            self._processes[pid] = psutil.Process(pid)
        return self._processes[pid]

    def _proc_name(self, pid: Optional[int]) -> str:
        """Process name for a pid, memoised for the duration of one scan.

        A busy host has thousands of sockets but only dozens of owning
        processes, and every miss here is a /proc walk. Without the cache the
        scanner re-reads the same process name once per socket, every three
        seconds."""
        if not pid:
            return ""
        cached = self._pid_names.get(pid)
        if cached is not None:
            return cached
        try:
            name = self._process_object(pid).name()
        except (psutil.NoSuchProcess, psutil.AccessDenied, psutil.ZombieProcess):
            name = ""
        self._pid_names[pid] = name
        return name

    def _exe_flags(self, pid) -> List[str]:
        """Integrity flags for a pid's binary, memoised per scan like the
        rest of the process identity."""
        if not pid:
            return []
        flags = self._exe_flag_cache.get(pid)
        if flags is None:
            flags = self._exe_flag_cache[pid] = executable_flags(read_exe_link(pid))
        return list(flags)

    def _proc_identity(self, pid):
        if not pid:
            return "", 0.0
        if pid in self._identities:
            return self._identities[pid]
        executable, started = "", 0.0
        try:
            process = self._process_object(pid)
            try:
                value = process.create_time()
                if isinstance(value, (int, float)):
                    started = float(value)
            except (psutil.Error, OSError):
                pass
            try:
                value = process.exe()
                if isinstance(value, str):
                    executable = value
            except (psutil.Error, OSError):
                pass
        except (psutil.Error, OSError):
            pass
        self._identities[pid] = executable, started
        return executable, started

    def _process_info(self, pid: int) -> Optional[dict]:
        """name/parent/user/binary for one pid, or None if it is gone or
        hidden from us. Uses the per-scan process cache; every field is
        best-effort, because /proc answers some questions and not others
        for another user's process."""
        try:
            proc = self._process_object(pid)
        except (psutil.Error, OSError):
            return None
        info = {"pid": pid, "name": self._proc_name(pid), "ppid": 0, "user": "", "cmdline": ""}
        try:
            info["ppid"] = int(proc.ppid() or 0)
        except psutil.NoSuchProcess:
            return None
        except (psutil.Error, OSError, TypeError, ValueError):
            pass
        try:
            info["user"] = str(proc.username())
        except (psutil.Error, OSError, KeyError):
            pass
        try:
            info["cmdline"] = " ".join(str(a) for a in proc.cmdline())[:300]
        except (psutil.Error, OSError, TypeError):
            pass
        executable, started = self._proc_identity(pid)
        info.update(executable=executable, started=started, exe_flags=self._exe_flags(pid))
        return info

    MAX_EVENTS_PER_SCAN = 1000

    def _drain_events(self, seen_by_scans: set, now: float) -> List[ConnPoint]:
        """Turn queued close events into contacts and closed lifecycle rows.

        Skipped: anything a scan already tracked (the tracker reports its
        close itself) and repeats beyond MAX_EVENTS_PER_SCAN. Each one is an
        "opened" contact stamped with the moment the kernel closed it, which
        is exactly the sighting the beacon detector wants."""
        if self.events is None:
            return []
        points: List[ConnPoint] = []
        for event in self.events.drain()[-self.MAX_EVENTS_PER_SCAN:]:
            ident = (event["proto"], event["local_ip"], event["local_port"],
                     event["ip"], event["port"])
            if ident in seen_by_scans:
                continue
            pid = self._owners.get((event["proto"], event["local_ip"], event["local_port"]), 0)
            ip, port, proto, ts = event["ip"], event["port"], event["proto"], event["ts"]
            lat, lon, where, country = self._geo_lookup(ip)
            asn = self._asn_lookup(ip) if not is_privateish(ip) else ""
            executable, started = self._proc_identity(pid) if pid else ("", 0.0)
            point = ConnPoint(
                ip=ip, port=port, proto=proto, lat=lat or 0.0, lon=lon or 0.0,
                label=f"{ip}:{port} ({proto}) — {where}", ts=ts,
                process=self._proc_name(pid) if pid else "", asn=asn,
                state="CLOSED", country=country, host=self.rdns.get(ip) or "",
                domain=self.domains.get(ip) if self.domains is not None else "",
                location=where, pid=pid, executable=executable, process_started=started,
                local_ip=event["local_ip"], local_port=event["local_port"],
                connection_id=uuid.uuid4().hex, lifecycle="opened", source="event",
                exe_flags=self._exe_flags(pid) if pid else [])
            points.append(point)
            row = dict(point.__dict__, first_seen=ts, last_seen=ts, hits=1,
                       lifecycle="closed", closed_at=ts)
            self.lifecycle_rows.append(row)
        return points

    def lineage(self, pid) -> List[str]:
        """Names from the oldest known ancestor down to pid itself."""
        chain, seen = [], set()
        pid = int(pid or 0)
        while pid and pid in self.process_table and pid not in seen and len(chain) < LINEAGE_DEPTH:
            seen.add(pid)
            info = self.process_table[pid]
            chain.append(str(info.get("name") or pid))
            pid = int(info.get("ppid") or 0)
        return list(reversed(chain))

    def _annotate(self, point: dict):
        names = self.lineage(point.get("pid"))
        if len(names) >= 2:
            point["parent"] = names[-2]
        if names:
            point["lineage"] = LINEAGE_SEP.join(names)

    def _build_process_table(self, pids) -> Dict[int, dict]:
        """Every socket owner plus its chain of parents up to init, so the
        tree shows *who started* the program that is talking."""
        table: Dict[int, dict] = {}
        pending = [int(p) for p in pids if p]
        while pending:
            pid = pending.pop()
            if pid in table or pid <= 0:
                continue
            info = self._process_info(pid)
            if info is None:
                continue
            table[pid] = info
            if info["ppid"] and info["ppid"] not in table:
                pending.append(info["ppid"])
        return table

    def _scan_psutil(self) -> Tuple[List[ConnPoint], List[ListenPoint], Dict[str, int]]:
        """One pass over the socket table: new remote contacts, the current
        listening set, and a histogram of connection states. All three come
        from the same syscall — the listeners and the states used to be
        discarded, which is most of what psutil actually hands us."""
        out: List[ConnPoint] = []
        listening: List[ListenPoint] = []
        state_counts: Dict[str, int] = {}
        self._pid_names = {}
        self._identities = {}
        self._processes = {}
        self._exe_flag_cache = {}
        remote = unattributed = 0
        try:
            conns = psutil.net_connections(kind="inet")
        except Exception as e:
            self.lifecycle_tracker.continuous = False
            self.lifecycle_rows = []
            self.scan_error = f"net_connections failed: {e}"
            self.on_event(f"[!] {self.scan_error}")
            return out, listening, state_counts

        self.scan_error = ""
        now = time.time()
        cutoff = now - 600
        self._seen = {k: t for k, t in self._seen.items() if t >= cutoff}
        # Local socket -> owner, kept one scan back as well: a socket that a
        # close event reports is gone by the time the event is read.
        previous_owners, owners_now = self._owners, {}
        for c in conns:
            if c.pid and c.laddr:
                owners_now[("udp" if c.type == socket.SOCK_DGRAM else "tcp",
                            normalize_ip(c.laddr.ip), int(c.laddr.port))] = int(c.pid)
            status = (c.status or "").upper()
            if status and status != "NONE":
                state_counts[status] = state_counts.get(status, 0) + 1

            udp = c.type == socket.SOCK_DGRAM
            if not c.raddr:
                # A UDP socket has no LISTEN state — psutil reports NONE for
                # every one of them — but a bound UDP socket still receives
                # from whatever its bind address lets in. Keying the listening
                # set on CONN_LISTEN alone silently dropped every one of them,
                # so DNS, SSDP, WireGuard and friends never showed up on the
                # tab that calls itself the attack surface. This is the set
                # `ss -ltun` reports.
                if c.laddr and (status == psutil.CONN_LISTEN or udp):
                    lip = self._normalize_ip(c.laddr.ip)
                    lport = int(c.laddr.port)
                    exposure = exposure_class(c.laddr.ip)
                    listening.append(ListenPoint(
                        ip=lip, port=lport,
                        proto="udp" if udp else "tcp",
                        process=self._proc_name(c.pid), pid=int(c.pid or 0),
                        exposure=exposure, note=listener_risk(lport, exposure),
                    ))
                continue
            # Normalize first: an IPv4-mapped v6 socket and a plain v4
            # socket to the same endpoint must share one dedupe key, and
            # ::ffff:127.0.0.1 has to be filtered as loopback.
            ip = self._normalize_ip(c.raddr.ip)
            port = int(c.raddr.port)
            proto = "udp" if udp else "tcp"
            key = f"{proto}:{ip}:{port}"
            if is_loopback_ip(ip):
                continue

            # Counted before the dedupe, over the whole socket table: the
            # share of sockets whose owner the kernel will not name is a fact
            # about this process's privileges, not about the handful of
            # endpoints that happened to be new this scan. Reading c.pid is
            # free — _proc_name, which walks /proc, stays behind the dedupe.
            remote += 1
            if not c.pid:
                unattributed += 1

            proc_name = self._proc_name(c.pid)
            executable, process_started = self._proc_identity(c.pid)

            lat, lon, where, country = self._geo_lookup(ip)
            asn = self._asn_lookup(ip) if not self._is_privateish(ip) else ""
            label = f"{ip}:{port} ({proto}) — {where}"
            out.append(ConnPoint(ip=ip, port=port, proto=proto,
                                 lat=lat or 0.0, lon=lon or 0.0, label=label, ts=now,
                                 process=proc_name, asn=asn, state=status,
                                 country=country, host=self.rdns.get(ip) or "",
                                 domain=self.domains.get(ip) if self.domains is not None else "",
                                 location=where, pid=int(c.pid or 0),
                                 executable=executable, process_started=process_started,
                                 local_ip=normalize_ip(c.laddr.ip) if c.laddr else "",
                                 local_port=int(c.laddr.port) if c.laddr else 0,
                                 exe_flags=self._exe_flags(c.pid)))

        seen_by_scans = {key[:5] for key in self.lifecycle_tracker.active}
        self.lifecycle_rows = self.lifecycle_tracker.update([p.__dict__ for p in out], now)
        self._owners = {**previous_owners, **owners_now}
        event_points = self._drain_events(seen_by_scans, now)
        out = []
        for row in self.lifecycle_rows:
            if row["lifecycle"] == "closed":
                continue
            key = f"{row['proto']}:{row['ip']}:{row['port']}"
            if row["lifecycle"] != "opened" and key in self._seen and now - self._seen[key] < 20:
                continue
            self._seen[key] = now
            out.append(ConnPoint(**{k: row[k] for k in ConnPoint.__dataclass_fields__}))
        out.extend(event_points)

        if self.collect_processes:
            owners = {row.get("pid") for row in self.lifecycle_rows
                      if row.get("lifecycle") != "closed"}
            owners.update(lp.pid for lp in listening)
            self.process_table = self._build_process_table(owners)
            for row in self.lifecycle_rows:
                self._annotate(row)
            for point in out:
                self._annotate(point.__dict__)

        self.scan_stats = {
            "remote": remote,
            "unattributed": unattributed,
            "listeners": len(listening),
            "elevated": int(is_elevated()),
            "events": len(event_points),
        }
        return out, listening, state_counts
