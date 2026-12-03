"""The names programs actually looked up, from systemd-resolved.

A PTR record answers "what does this address call itself", which for cloud
and CDN addresses is `ec2-3-...compute.amazonaws.com` or nothing. What the
user wants to know is what the program *asked for*. systemd-resolved can
stream every answer it gives (`resolvectl monitor`); remembering
address → queried name lets a contact show the domain that led to it.

Every query is also queued (drain_queries()) for the DNS signal detectors in
core/detect/dns.py — tunnel-like names and NXDOMAIN bursts — answered or not.

The monitor socket is root-only on stock systemd, so this works when the app
runs as root (or under a polkit/socket arrangement that grants access) and
says so plainly otherwise. Nothing is captured off the wire.
"""
import collections
import json
import shutil
import subprocess
import threading
import time
from typing import Callable, Dict, Iterable, List, Optional, Tuple

from blackice.util.net import normalize_ip
from blackice.util.runtime import line_buffered

COMMAND = ("resolvectl", "monitor", "--json=short")

#: DNS RR types carrying addresses
TYPE_A, TYPE_AAAA, TYPE_CNAME = 1, 28, 5


def _address(rr: dict) -> str:
    """The address in an A/AAAA resource record, as text."""
    raw = rr.get("address")
    key = rr.get("key") or {}
    rtype = key.get("type")
    if isinstance(raw, str):
        return normalize_ip(raw)
    if isinstance(raw, list) and all(isinstance(b, int) for b in raw):
        data = bytes(raw)
        import ipaddress
        try:
            if rtype == TYPE_A or len(data) == 4:
                return str(ipaddress.IPv4Address(data))
            if rtype == TYPE_AAAA or len(data) == 16:
                return normalize_ip(str(ipaddress.IPv6Address(data)))
        except ValueError:
            return ""
    return ""


def parse_monitor_record(record: dict) -> List[Tuple[str, str]]:
    """[(address, queried name)] from one resolved monitor message.

    The name is the *question*, not the final CNAME target: a program that
    asked for `updates.example.com` and was handed a CDN alias asked for
    `updates.example.com`, and that is the name worth showing."""
    if not isinstance(record, dict):
        return []
    questions = record.get("question") or record.get("collectedQuestions") or []
    asked = ""
    for q in questions:
        if isinstance(q, dict) and q.get("type") in (TYPE_A, TYPE_AAAA) and q.get("name"):
            asked = str(q["name"]).rstrip(".")
            break
    out: List[Tuple[str, str]] = []
    for entry in record.get("answer") or []:
        rr = entry.get("rr") if isinstance(entry, dict) else None
        if not isinstance(rr, dict):
            continue
        key = rr.get("key") or {}
        if key.get("type") not in (TYPE_A, TYPE_AAAA):
            continue
        address = _address(rr)
        name = asked or str(key.get("name", "")).rstrip(".")
        if address and name:
            out.append((address, name))
    return out


def parse_monitor_query(record: dict) -> Optional[Tuple[str, int]]:
    """(queried name, rcode) from one resolved monitor message, for the DNS
    signal detectors — every query, answered or failed. None for messages
    that are not query results (the initial `{"ready":true}`)."""
    if not isinstance(record, dict) or "rcode" not in record and "state" not in record:
        return None
    questions = record.get("question") or record.get("collectedQuestions") or []
    for q in questions:
        if isinstance(q, dict) and q.get("name"):
            try:
                rcode = int(record.get("rcode") or 0)
            except (TypeError, ValueError):
                rcode = 0
            return str(q["name"]).rstrip("."), rcode
    return None


def _decode(line: str) -> Optional[dict]:
    line = (line or "").strip()
    if not line.startswith("{"):
        return None
    try:
        record = json.loads(line)
    except ValueError:
        return None
    return record if isinstance(record, dict) else None


def parse_monitor_line(line: str) -> List[Tuple[str, str]]:
    record = _decode(line)
    return parse_monitor_record(record) if record is not None else []



class DomainCache:
    """address -> the name most recently resolved to it, bounded and aged.

    Several names can share an address (one CDN edge serves thousands of
    sites); the most recent lookup wins, which is the one a connection that
    follows it most likely belongs to."""

    def __init__(self, capacity: int = 8192, ttl: float = 6 * 3600.0):
        self.capacity, self.ttl = capacity, ttl
        self._lock = threading.Lock()
        self._map: "collections.OrderedDict[str, Tuple[str, float]]" = collections.OrderedDict()

    def __len__(self) -> int:
        return len(self._map)

    def put(self, address: str, name: str, now: Optional[float] = None):
        now = time.time() if now is None else now
        with self._lock:
            self._map.pop(address, None)
            self._map[address] = (name, now)
            while len(self._map) > self.capacity:
                self._map.popitem(last=False)

    def get(self, address: str, now: Optional[float] = None) -> str:
        now = time.time() if now is None else now
        with self._lock:
            hit = self._map.get(normalize_ip(address))
        if hit is None or now - hit[1] > self.ttl:
            return ""
        return hit[0]


class DnsMonitor(threading.Thread):
    """Reads `resolvectl monitor --json=short` and fills a DomainCache.

    on_answer(address, name) is called from this thread for every new pair;
    on_state(text) once when it becomes clear whether the stream works."""

    def __init__(self, cache: Optional[DomainCache] = None,
                 command: Iterable[str] = COMMAND,
                 on_answer: Optional[Callable[[str, str], None]] = None,
                 on_state: Optional[Callable[[str], None]] = None):
        super().__init__(name="blackice-dns", daemon=True)
        self.cache = cache if cache is not None else DomainCache()
        self.command = list(command)
        self.on_answer = on_answer
        self.on_state = on_state
        self.state = "starting"
        self.answers = 0
        #: (name, rcode, ts) for every query seen, for drain_queries(); a
        #: bounded deque, so a consumer that stops draining costs nothing
        self._queries: "collections.deque" = collections.deque(maxlen=20000)
        self._proc: Optional[subprocess.Popen] = None
        self._stopping = False

    @staticmethod
    def available(command: Iterable[str] = COMMAND) -> bool:
        return bool(shutil.which(list(command)[0]))

    def drain_queries(self) -> List[Tuple[str, int, float]]:
        """Every query seen since the last call, oldest first. Safe from any
        thread: deque appends and pops are atomic."""
        out = []
        while True:
            try:
                out.append(self._queries.popleft())
            except IndexError:
                return out

    def _set_state(self, text: str):
        self.state = text
        if self.on_state:
            self.on_state(text)

    def run(self):
        if not self.available(self.command):
            self._set_state(f"unavailable: {self.command[0]} not found")
            return
        try:
            self._proc = subprocess.Popen(line_buffered(self.command), stdout=subprocess.PIPE,
                                          stderr=subprocess.PIPE, text=True, bufsize=1)
        except OSError as e:
            self._set_state(f"unavailable: {e}")
            return
        live = False
        try:
            for line in self._proc.stdout:
                if self._stopping:
                    break
                record = _decode(line)
                pairs = parse_monitor_record(record) if record is not None else []
                query = parse_monitor_query(record) if record is not None else None
                if query is not None:
                    self._queries.append((query[0], query[1], time.time()))
                if not live and line.strip():
                    live = True
                    self._set_state("live")
                for address, name in pairs:
                    if self.cache.get(address) == name:
                        continue
                    self.cache.put(address, name)
                    self.answers += 1
                    if self.on_answer:
                        self.on_answer(address, name)
        except (ValueError, OSError):  # stop() closed the pipe under us
            return
        code = self._proc.wait()
        try:
            err = (self._proc.stderr.read() or "").strip() if self._proc.stderr else ""
        except (ValueError, OSError):
            err = ""
        self._close_streams()
        if self._stopping:
            return
        if "ermission denied" in err or "Access denied" in err:
            self._set_state("unavailable: the resolved monitor needs root")
        elif not live:
            self._set_state(f"unavailable: {err.splitlines()[-1] if err else f'exit {code}'}")
        else:
            self._set_state(f"stopped (exit {code})")

    def stop(self):
        self._stopping = True
        if self._proc is not None and self._proc.poll() is None:
            try:
                self._proc.terminate()
                self._proc.wait(2)
            except Exception:
                try:
                    self._proc.kill()
                except Exception:
                    pass
        self._close_streams()

    def _close_streams(self):
        if self._proc is not None:
            for stream in (self._proc.stdout, self._proc.stderr):
                try:
                    if stream is not None:
                        stream.close()
                except Exception:
                    pass
