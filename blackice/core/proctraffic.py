"""Per-process and per-peer TCP byte counters from `ss -tinp`."""
import os
import re
import shutil
import subprocess
from typing import Dict, List, Optional, Tuple


from blackice.core.util import normalize_ip


_SS_BYTES_RECV = re.compile(r"\bbytes_received:(\d+)")


_SS_BYTES_SENT = re.compile(r"\bbytes_sent:(\d+)")


_SS_BYTES_ACKED = re.compile(r"\bbytes_acked:(\d+)")


_SS_USER = re.compile(r'users:\(\("([^"]+)",pid=(\d+)')


UNATTRIBUTED = "(other users)"


def is_elevated() -> bool:
    """True when this process can see every socket's owning pid."""
    try:
        return os.geteuid() == 0
    except AttributeError:  # not POSIX
        return False


def attribution_summary(stats: Dict[str, int]) -> str:
    """How much of the socket table this process is actually allowed to read.

    Linux hands /proc/net/tcp to anybody, but mapping a socket to the process
    that owns it means walking /proc/<pid>/fd, which is readable only for
    your own processes. Unprivileged, roughly half the Process column comes
    back blank — and a blank cell reads as "no process", not as "not
    permitted to know". Saying which it is costs one status field."""
    if stats.get("elevated"):
        return "all processes (root)"
    remote = int(stats.get("remote", 0) or 0)
    blank = int(stats.get("unattributed", 0) or 0)
    if not remote or not blank:
        return "own processes"
    return f"own processes ({blank * 100 // remote}% unattributed)"


def split_endpoint(text: str) -> Tuple[str, int]:
    """`ss`'s address notation -> (ip, port).

    Three shapes have to survive this: "1.2.3.4:443", "[2001:db8::1]:443"
    and "[::ffff:1.2.3.4]:443" — the last one is how the kernel renders a v4
    connection on a v6 socket, and it has to come back as plain 1.2.3.4 or it
    will not join to the contact the scanner recorded."""
    raw = (text or "").strip()
    if raw.startswith("["):
        host, _, rest = raw.partition("]")
        ip, port = host[1:], rest.lstrip(":")
    else:
        ip, _, port = raw.rpartition(":")
        if not ip:
            return "", 0
    try:
        return normalize_ip(ip), int(port)
    except ValueError:
        return normalize_ip(ip), 0


class ProcTrafficSampler:
    """Per-process network bytes, taken from the kernel's own TCP counters.

    The STATS tab used to rank processes by *endpoint count* with a comment
    admitting that psutil exposes no per-process byte counter on Linux. That
    is true of psutil, but not of the kernel: `ss -tinp` prints the tcp_info
    block for every socket, which carries bytes_received and bytes_sent, next
    to the pid that owns it. Summing per-socket deltas per process gives real
    bytes without a packet capture, a kernel module or root.

    What it does not give:
      * UDP — tcp_info is TCP only, so a QUIC-heavy process reads low;
      * sockets belonging to other users, whose owner the kernel will not
        name without root — those bytes are counted under UNATTRIBUTED
        rather than dropped, so the totals stay honest;
      * a socket that opened and closed entirely between two samples.
    """

    COMMAND = ("ss", "-tinpH")
    TIMEOUT = 4.0
    MAX_FAILURES = 3
    MAX_PROCESSES = 512
    MAX_PEERS = 4000

    def __init__(self, command: Optional[Tuple[str, ...]] = None):
        self.command = tuple(command or self.COMMAND)
        self.totals: Dict[str, Tuple[int, int]] = {}
        # Same deltas, bucketed by the endpoint instead of the process. The
        # per-socket numbers were already being parsed and then collapsed
        # away; keeping this second bucket is what lets the contact table say
        # how much an endpoint actually moved.
        self.peers: Dict[str, Tuple[int, int]] = {}
        self.error = ""
        self.enabled = self.available(self.command[0])
        if not self.enabled:
            self.error = f"{self.command[0]} not found"
        self._last: Dict[str, Tuple[int, int]] = {}
        self._peer_keys: Dict[str, str] = {}
        self._failures = 0
        # Sockets already open at startup carry a counter that accrued before
        # anyone was watching. Counting it would attribute a morning's
        # download to the first three seconds of the session, so the first
        # sample only records where every socket started.
        self._primed = False

    @staticmethod
    def available(binary: str = "ss") -> bool:
        return bool(shutil.which(binary))

    def _run(self) -> Optional[str]:
        try:
            proc = subprocess.run(self.command, capture_output=True, text=True,
                                  timeout=self.TIMEOUT, check=False)
        except (OSError, subprocess.SubprocessError) as e:
            self._failures += 1
            self.error = str(e)
            if self._failures >= self.MAX_FAILURES:
                self.enabled = False
            return None
        if proc.returncode != 0:
            self._failures += 1
            self.error = (proc.stderr or "").strip() or f"exit {proc.returncode}"
            if self._failures >= self.MAX_FAILURES:
                self.enabled = False
            return None
        self._failures = 0
        return proc.stdout

    @staticmethod
    def parse(text: str) -> Dict[str, Tuple[str, int, int]]:
        """`ss` output -> {socket key: (process, bytes_received, bytes_sent)}.

        One socket spans two lines: the address line, then an indented
        tcp_info line. A socket without an info line (a non-established one)
        simply has no counters to read."""
        out: Dict[str, Tuple[str, int, int]] = {}
        key: Optional[str] = None
        proc = UNATTRIBUTED
        for raw in (text or "").splitlines():
            if not raw.strip():
                continue
            if raw[0].isspace():
                if key is None:
                    continue
                rx = _SS_BYTES_RECV.search(raw)
                # bytes_sent is newer than bytes_acked; older kernels only
                # report what the peer acknowledged.
                tx = _SS_BYTES_SENT.search(raw) or _SS_BYTES_ACKED.search(raw)
                if rx or tx:
                    out[key] = (proc,
                                int(rx.group(1)) if rx else 0,
                                int(tx.group(1)) if tx else 0)
                key = None
                continue
            parts = raw.split()
            if len(parts) < 5:
                key = None
                continue
            key = f"{parts[3]}|{parts[4]}"
            owner = _SS_USER.search(raw)
            proc = owner.group(1) if owner else UNATTRIBUTED
        return out

    @staticmethod
    def peer_key(socket_key: str) -> str:
        """Contact key ("tcp:ip:port") for the remote end of a socket key.

        `ss -t` only ever reports TCP, so the proto is not in doubt."""
        _local, _, peer = socket_key.partition("|")
        ip, port = split_endpoint(peer)
        return f"tcp:{ip}:{port}" if ip else ""

    def _accumulate(self, seen: Dict[str, Tuple[str, int, int]]):
        for key, (proc, rx, tx) in seen.items():
            prev = self._last.get(key)
            if prev is None:
                # Unknown socket: brand new if we have sampled before,
                # pre-existing if this is the first pass.
                d_rx, d_tx = (rx, tx) if self._primed else (0, 0)
            elif rx < prev[0] or tx < prev[1]:
                # Counters only climb, so a drop means the address pair was
                # reused by a different socket. Treat it as a new one.
                d_rx, d_tx = rx, tx
            else:
                d_rx, d_tx = rx - prev[0], tx - prev[1]
            if not (d_rx or d_tx):
                continue
            total_rx, total_tx = self.totals.get(proc, (0, 0))
            self.totals[proc] = (total_rx + d_rx, total_tx + d_tx)
            peer = self._peer_keys.get(key)
            if peer is None:
                peer = self._peer_keys[key] = self.peer_key(key)
            if peer:
                # Several sockets to one endpoint simply add up, which is
                # what somebody asking "how much did this host pull" means.
                peer_rx, peer_tx = self.peers.get(peer, (0, 0))
                self.peers[peer] = (peer_rx + d_rx, peer_tx + d_tx)
        # Closed sockets leave _last; their bytes stay in the totals.
        self._last = {k: (rx, tx) for k, (_p, rx, tx) in seen.items()}
        self._peer_keys = {k: v for k, v in self._peer_keys.items() if k in self._last}
        self._primed = True
        if len(self.totals) > self.MAX_PROCESSES:
            keep = sorted(self.totals.items(), key=lambda kv: -sum(kv[1]))
            self.totals = dict(keep[:self.MAX_PROCESSES])
        if len(self.peers) > self.MAX_PEERS:
            keep = sorted(self.peers.items(), key=lambda kv: -sum(kv[1]))
            self.peers = dict(keep[:self.MAX_PEERS])

    def peer_totals(self) -> Dict[str, Tuple[int, int]]:
        """{contact key: (rx_bytes, tx_bytes)} since startup."""
        return dict(self.peers)

    def sample(self) -> Dict[str, Tuple[int, int]]:
        """Refresh and return {process: (rx_bytes, tx_bytes)} since startup."""
        if not self.enabled:
            return dict(self.totals)
        text = self._run()
        if text is None:
            return dict(self.totals)
        self._accumulate(self.parse(text))
        return dict(self.totals)

    def top(self, limit: int = 8) -> List[Tuple[str, int]]:
        """Processes by total bytes moved, busiest first."""
        rows = [(proc, rx + tx) for proc, (rx, tx) in self.totals.items() if rx + tx]
        return sorted(rows, key=lambda kv: (-kv[1], kv[0]))[:limit]
