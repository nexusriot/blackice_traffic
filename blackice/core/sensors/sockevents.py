"""Sockets the scans never see, from the kernel's own close events.

A scan every few seconds misses anything that opens and closes in between —
a DNS query to an outside resolver, a one-shot UDP beacon, a QUIC probe.
`ss -E` subscribes to sock_diag destroy notifications and prints each socket
as the kernel tears it down, unprivileged.

What it delivers in practice (checked on Linux 7.0, iproute2 6.1, as an
ordinary user): every TCP socket teardown with its peer address — completed
connections, refused ones and timed-out SYNs alike, which makes a beacon to
a dead server visible. UDP teardowns are reported too, but usually with the
addresses already cleared, and those are skipped. A destroyed socket has no
owner any more, so a process name is only attached when a scan saw the same
local socket earlier.
"""
import collections
import shutil
import subprocess
import threading
import time
from typing import Deque, Iterable, List, Optional

from blackice.core.sensors.proctraffic import split_endpoint
from blackice.util.net import is_loopback_ip, normalize_ip
from blackice.util.runtime import line_buffered

COMMAND = ("ss", "-E", "-a", "-n", "-H", "-t", "-u")
UNSPECIFIED = {"", "*", "0.0.0.0", "::"}


def parse_event_line(line: str, now: Optional[float] = None) -> Optional[dict]:
    """One `ss -E -a -n -H -t -u` line -> {proto, state, local_ip, local_port,
    ip, port, ts}, or None for anything without a remote peer.

    With both -t and -u, ss prints a Netid column first; with one of them it
    does not, so both shapes are accepted."""
    parts = (line or "").split()
    if len(parts) < 5:
        return None
    if parts[0] in ("tcp", "udp"):
        proto, parts = parts[0], parts[1:]
    else:
        proto = "udp"
    if len(parts) < 5:
        return None
    state, local, peer = parts[0], parts[3], parts[4]
    peer_ip, peer_port = split_endpoint(peer.replace(":*", ":0"))
    local_ip, local_port = split_endpoint(local.replace(":*", ":0"))
    peer_ip, local_ip = normalize_ip(peer_ip), normalize_ip(local_ip)
    if peer_ip in UNSPECIFIED or is_loopback_ip(peer_ip):
        return None
    return {"proto": proto, "state": state.upper(), "local_ip": local_ip,
            "local_port": int(local_port or 0), "ip": peer_ip, "port": int(peer_port or 0),
            "ts": time.time() if now is None else float(now)}



class SocketEventMonitor(threading.Thread):
    """Runs `ss -E` and queues parsed close events for the scanner to drain."""

    MAX_QUEUED = 5000

    def __init__(self, command: Iterable[str] = COMMAND):
        super().__init__(name="blackice-sockevents", daemon=True)
        self.command = list(command)
        self.state = "starting"
        self.received = 0
        self.dropped = 0
        self._queue: Deque[dict] = collections.deque()
        self._lock = threading.Lock()
        self._proc: Optional[subprocess.Popen] = None
        self._stopping = False

    @staticmethod
    def available(command: Iterable[str] = COMMAND) -> bool:
        return bool(shutil.which(list(command)[0]))

    def push(self, event: dict):
        with self._lock:
            if len(self._queue) >= self.MAX_QUEUED:
                self._queue.popleft()
                self.dropped += 1
            self._queue.append(event)
            self.received += 1

    def drain(self) -> List[dict]:
        with self._lock:
            events = list(self._queue)
            self._queue.clear()
        return events

    def run(self):
        if not self.available(self.command):
            self.state = f"unavailable: {self.command[0]} not found"
            return
        try:
            self._proc = subprocess.Popen(line_buffered(self.command), stdout=subprocess.PIPE,
                                          stderr=subprocess.DEVNULL, text=True, bufsize=1)
        except OSError as e:
            self.state = f"unavailable: {e}"
            return
        self.state = "live"
        try:
            for line in self._proc.stdout:
                if self._stopping:
                    break
                event = parse_event_line(line)
                if event is not None:
                    self.push(event)
        except (ValueError, OSError):  # stop() closed the pipe under us
            return
        code = self._proc.wait()
        self._close_streams()
        if not self._stopping:
            self.state = f"stopped (exit {code})"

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
