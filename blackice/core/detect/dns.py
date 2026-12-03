"""What the resolver traffic itself says: tunnel-like names, NXDOMAIN bursts.

Fed with every query systemd-resolved answers (`resolvectl monitor`, root
only), not just the ones that lead to a connection. Two shapes are worth a
look on any machine and need no history:

* **Tunnel-like names.** Data smuggled over DNS (iodine, dnscat2, most C2
  frameworks' DNS channel) is encoded into subdomain labels: long, random
  looking, and different on every query, all under one domain the operator
  controls. One such name means nothing — CDNs and telemetry mint opaque
  hostnames too — so this counts *distinct* high-entropy names under the same
  base domain in a window and reports the pile.
* **NXDOMAIN bursts.** Malware with a domain generation algorithm tries
  dozens of made-up domains until one resolves. A burst of lookups failing
  for many *different* base domains is that shape; one typo, or a search
  domain appended to a short name, fails under one base and is not counted.

Both are measurements, reported as findings for a person to judge, like a
beacon's period. The resolver does not say which program asked, so these are
about the machine; the per-program domain baseline lives in ProcessBaseline.
"""
import collections
import math
from typing import Deque, Dict, List, Optional, Tuple

#: DNS response code for "no such domain"
RCODE_NXDOMAIN = 3

#: second-level labels under which registrations happen one level deeper
#: (example.co.uk, example.com.au). A short fixed list rather than the full
#: public suffix list: a wrong guess only merges or splits a count.
_SECOND_LEVEL = frozenset(("co", "com", "net", "org", "gov", "ac", "edu", "ne", "or",
                           "go", "gob", "mil", "ltd", "plc"))

#: names that never leave the LAN; failures there are configuration, not DGA
_LOCAL_SUFFIXES = (".local", ".lan", ".home", ".home.arpa", ".localdomain", ".internal",
                   ".arpa", ".corp", ".intranet")

DNS_TUNNEL = "DNS TUNNEL-LIKE"
DNS_NXDOMAIN = "DNS NXDOMAIN BURST"


def normalize_name(name: str) -> str:
    return str(name or "").strip().rstrip(".").lower()


def base_domain(name: str) -> str:
    """The registrable part: a.b.example.com -> example.com,
    x.example.co.uk -> example.co.uk."""
    labels = [label for label in normalize_name(name).split(".") if label]
    if len(labels) <= 2:
        return ".".join(labels)
    if labels[-2] in _SECOND_LEVEL and len(labels[-1]) == 2:
        return ".".join(labels[-3:])
    return ".".join(labels[-2:])


def entropy(text: str) -> float:
    """Shannon entropy in bits per character."""
    if not text:
        return 0.0
    counts = collections.Counter(text)
    n = float(len(text))
    return -sum(c / n * math.log2(c / n) for c in counts.values())


#: a label this long is close to the 63-byte limit: room for a payload
LONG_LABEL = 52
#: below this many characters of subdomain, entropy is not measurable
MIN_ENCODED = 24
#: bits/char: base32/base64/hex payloads sit above ~3.7 at this length,
#: words and hyphenated product names well below
HIGH_ENTROPY = 3.6


def tunnel_like(name: str) -> bool:
    """Does this name's subdomain look like encoded data?"""
    name = normalize_name(name)
    base = base_domain(name)
    if len(name) <= len(base) + 1:
        return False
    sub = name[:-len(base) - 1]
    labels = sub.split(".")
    if max(len(label) for label in labels) >= LONG_LABEL:
        return True
    compact = sub.replace(".", "").replace("-", "")
    if len(compact) < MIN_ENCODED:
        return False
    digits = sum(ch.isdigit() for ch in compact) / len(compact)
    # Reversed-IP lookups (DNSBLs, PTR-style names) are long and all digits,
    # and nothing anybody would call random.
    if digits > 0.8:
        return False
    return entropy(compact) >= HIGH_ENTROPY


def is_local_name(name: str) -> bool:
    name = normalize_name(name)
    return "." not in name or name.endswith(_LOCAL_SUFFIXES)


class DnsSignals:
    """Windowed counts over resolver traffic; feed() returns what to report.

    Each signal is reported again only after REPEAT seconds, with the count
    at that time, so a tunnel that keeps running keeps its finding's count
    and last-seen moving without flooding the log."""

    TUNNEL_WINDOW = 600.0
    TUNNEL_MIN_NAMES = 20
    NX_WINDOW = 300.0
    NX_MIN_DOMAINS = 25
    REPEAT = 1800.0
    #: base domains tracked at once; least recently queried go first
    MAX_BASES = 2000
    EXAMPLES = 3

    def __init__(self):
        #: base -> deque[(ts, name)] of distinct tunnel-like names
        self._tunnel: "collections.OrderedDict[str, Deque[Tuple[float, str]]]" = \
            collections.OrderedDict()
        #: deque[(ts, base, name)] of failed lookups
        self._nx: Deque[Tuple[float, str, str]] = collections.deque(maxlen=4096)
        self._reported: Dict[str, float] = {}
        self.queries = 0

    def feed(self, name: str, rcode: int, ts: float) -> List[dict]:
        """One answered query. Returns [{subject, label, examples}]."""
        name = normalize_name(name)
        if not name or is_local_name(name):
            return []
        self.queries += 1
        out: List[dict] = []
        if tunnel_like(name):
            report = self._feed_tunnel(name, ts)
            if report:
                out.append(report)
        if int(rcode or 0) == RCODE_NXDOMAIN:
            report = self._feed_nx(name, ts)
            if report:
                out.append(report)
        return out

    def _due(self, signal: str, ts: float) -> bool:
        last = self._reported.get(signal)
        if last is not None and ts - last < self.REPEAT:
            return False
        self._reported[signal] = ts
        return True

    def _feed_tunnel(self, name: str, ts: float) -> Optional[dict]:
        base = base_domain(name)
        names = self._tunnel.get(base)
        if names is None:
            if len(self._tunnel) >= self.MAX_BASES:
                self._tunnel.popitem(last=False)
            names = self._tunnel[base] = collections.deque(maxlen=self.TUNNEL_MIN_NAMES * 50)
        self._tunnel.move_to_end(base)
        while names and ts - names[0][0] > self.TUNNEL_WINDOW:
            names.popleft()
        if all(seen != name for _ts, seen in names):
            names.append((ts, name))
        if len(names) < self.TUNNEL_MIN_NAMES or not self._due(f"tunnel|{base}", ts):
            return None
        return {"subject": base,
                "label": f"{DNS_TUNNEL} {len(names)} high-entropy names under {base} "
                         f"in {self.TUNNEL_WINDOW / 60:.0f}m",
                "examples": [n for _ts, n in list(names)[-self.EXAMPLES:]]}

    def _feed_nx(self, name: str, ts: float) -> Optional[dict]:
        self._nx.append((ts, base_domain(name), name))
        while self._nx and ts - self._nx[0][0] > self.NX_WINDOW:
            self._nx.popleft()
        bases = {base for _ts, base, _name in self._nx}
        if len(bases) < self.NX_MIN_DOMAINS or not self._due("nxdomain", ts):
            return None
        examples, seen = [], set()
        for _ts, base, failed in reversed(self._nx):
            if base not in seen:
                seen.add(base)
                examples.append(failed)
            if len(examples) >= self.EXAMPLES:
                break
        return {"subject": "resolver",
                "label": f"{DNS_NXDOMAIN} {len(bases)} unknown domains in "
                         f"{self.NX_WINDOW / 60:.0f}m",
                "examples": examples}
