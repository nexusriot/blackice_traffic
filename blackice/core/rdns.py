"""Reverse DNS cache and forward-confirmation."""
import collections
import socket
import threading
import time
from typing import Optional, Tuple


from blackice.core.util import normalize_ip


class RDnsCache:
    """Bounded reverse-DNS cache with negative entries.

    A miss is cached as "" on purpose: most addresses have no PTR record, and
    without that the same dead lookup would be re-queued on every scan."""

    def __init__(self, capacity: int = 4096, ttl: float = 1800.0):
        self.capacity = capacity
        self.ttl = ttl
        self._items: "collections.OrderedDict[str, Tuple[str, float]]" = collections.OrderedDict()
        # Three threads touch this: the resolver writes, the scanner and the
        # GUI read. Without the lock an eviction between a lookup and the
        # following move_to_end raises KeyError.
        self._lock = threading.Lock()

    def __len__(self) -> int:
        with self._lock:
            return len(self._items)

    def get(self, ip: str) -> Optional[str]:
        """The hostname, "" for a known-nameless address, None if unknown."""
        with self._lock:
            item = self._items.get(ip)
            if item is None:
                return None
            host, ts = item
            if time.time() - ts > self.ttl:
                del self._items[ip]
                return None
            self._items.move_to_end(ip)
            return host

    def put(self, ip: str, host: str):
        with self._lock:
            self._items[ip] = (host or "", time.time())
            self._items.move_to_end(ip)
            while len(self._items) > self.capacity:
                self._items.popitem(last=False)


def reverse_lookup(ip: str) -> str:
    try:
        return socket.gethostbyaddr(ip)[0]
    except (OSError, socket.herror, socket.gaierror):
        return ""

def forward_confirmed(ip: str, host: str) -> bool:
    """Does the PTR name resolve back to the address it came from?

    A PTR record is set by whoever controls the address and can say
    anything at all — "trusted.google.com" costs its owner nothing. Only
    the forward lookup is published by the name's owner, so agreement
    between the two is the part that carries information.

    The whole answer set has to be checked, not the first address:
    anycast names like one.one.one.one resolve to several addresses, and
    comparing against one of them would flag Cloudflare as a forgery."""
    if not ip or not host:
        return False
    try:
        infos = socket.getaddrinfo(host, None)
    except (OSError, socket.gaierror, UnicodeError):
        return False
    return normalize_ip(ip) in {normalize_ip(str(i[4][0])) for i in infos}
