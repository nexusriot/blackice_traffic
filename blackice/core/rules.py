"""Watchlist rules, local blocklist includes and firewall-rule text."""
import ipaddress
import os
import sys
from dataclasses import dataclass
from typing import Dict, Iterable, List, Optional, Tuple


from blackice.core.util import normalize_ip


RULE_KINDS = ("cidr", "port", "asn", "country", "process", "host", "include")


#: A rule line starting with this word is an allow rule: same kinds, same
#: matching, opposite meaning. A contact it matches raises no watchlist hit,
#: no behavioural observation and no beacon report.
ALLOW = "allow"


class Blocklist:
    """A local file of addresses and networks, indexed for O(prefix lengths)
    lookup — a 100k-line list must not cost 100k comparisons per contact.

    Accepts what common lists ship as: one IP or CIDR per line, with `#` or
    `;` comments (FireHOL netsets, Spamhaus DROP, plain IP dumps). Anything
    else on a line after the first token is ignored; a first token that is
    not an address is counted and skipped, never fatal, because these files
    come from elsewhere and are not hand-edited here."""

    def __init__(self, path: str):
        self.path = path
        self.entries = 0
        self.skipped = 0
        # {version: {prefixlen: set(network >> host bits)}}
        self._index: Dict[int, Dict[int, set]] = {4: {}, 6: {}}

    @classmethod
    def from_lines(cls, path: str, lines: Iterable[str]) -> "Blocklist":
        bl = cls(path)
        for raw in lines:
            line = raw.split("#", 1)[0].split(";", 1)[0].strip()
            if not line:
                continue
            token = line.split()[0]
            try:
                net = ipaddress.ip_network(token, strict=False)
            except ValueError:
                bl.skipped += 1
                continue
            bits = net.max_prefixlen
            table = bl._index[net.version].setdefault(net.prefixlen, set())
            table.add(int(net.network_address) >> (bits - net.prefixlen))
            bl.entries += 1
        return bl

    def contains(self, address) -> bool:
        if address is None:
            return False
        if address.version == 6 and address.ipv4_mapped is not None:
            address = address.ipv4_mapped
        value = int(address)
        bits = address.max_prefixlen
        for prefixlen, table in self._index[address.version].items():
            if (value >> (bits - prefixlen)) in table:
                return True
        return False


#: (abspath) -> ((mtime_ns, size), Blocklist). The editor re-parses the
#: watchlist on every keystroke; re-reading a large list each time would not do.
_BLOCKLIST_CACHE: Dict[str, Tuple[Tuple[int, int], "Blocklist"]] = {}


def load_blocklist(path: str) -> "Blocklist":
    """Parse (or reuse) a local blocklist. Raises OSError if unreadable."""
    path = os.path.abspath(path)
    st = os.stat(path)
    stamp = (st.st_mtime_ns, st.st_size)
    cached = _BLOCKLIST_CACHE.get(path)
    if cached is not None and cached[0] == stamp:
        return cached[1]
    with open(path, encoding="utf-8", errors="replace") as f:
        bl = Blocklist.from_lines(path, f)
    _BLOCKLIST_CACHE[path] = (stamp, bl)
    return bl


@dataclass
class WatchRule:
    kind: str
    value: str
    label: str = ""
    #: an allow rule suppresses what the other rules and detectors report
    allow: bool = False

    def describe(self) -> str:
        if not self.label and self.kind == "include":
            return f"LIST {os.path.basename(self.value)}"
        return self.label or f"{self.kind.upper()} {self.value}"

    def text(self) -> str:
        """The rule as a watchlist line."""
        bits = [ALLOW] if self.allow else []
        bits += [self.kind, self.value]
        if self.label:
            bits.append(self.label)
        return " ".join(bits)


class RuleSet:
    """Watchlist rules loaded from a plain, hand-editable text file.

    Deliberately not a threat feed: a bundled list of "bad" addresses is stale
    the day it ships and cannot be checked offline. What the user writes down
    is theirs, is auditable, and stays true."""

    def __init__(self, rules: Optional[List[WatchRule]] = None):
        self.rules: List[WatchRule] = list(rules or [])
        self.errors: List[str] = []
        #: informational lines (list sizes, skipped junk) — not problems
        self.notes: List[str] = []
        #: rule index -> Blocklist, for `include` rules that loaded
        self._lists: Dict[int, Blocklist] = {}
        # Keyed by position in self.rules: match() needs *this* rule's network,
        # and scanning a flat list for it made every contact cost
        # cidr-rules squared.
        self._nets: Dict[int, "ipaddress._BaseNetwork"] = {}
        self._reindex()

    def _reindex(self):
        self._nets = {}
        for idx, r in enumerate(self.rules):
            if r.kind != "cidr":
                continue
            try:
                self._nets[idx] = ipaddress.ip_network(r.value, strict=False)
            except ValueError:
                continue

    def __len__(self) -> int:
        return len(self.rules)

    @property
    def allow_count(self) -> int:
        return sum(1 for r in self.rules if r.allow)

    @property
    def list_entries(self) -> int:
        """Networks contributed by included blocklists."""
        return sum(bl.entries for bl in self._lists.values())

    def summary(self) -> str:
        extra = (f" + {self.list_entries} listed network(s) from {len(self._lists)} file(s)"
                 if self._lists else "")
        allows = self.allow_count
        allow = f" ({allows} allow)" if allows else ""
        return f"{len(self)} rule(s){allow}{extra}"

    @classmethod
    def parse(cls, text: str, base_dir: Optional[str] = None) -> "RuleSet":
        """`kind value [label...]`, one per line; # starts a comment.
        A malformed line is reported and skipped — never fatal, because this
        file is edited by hand while the app is running.

        `include PATH [label]` pulls in a local blocklist file (relative
        paths are taken from base_dir, normally the watchlist's folder). The
        file is still the user's: nothing is downloaded or refreshed.

        `allow KIND VALUE [label]` is the same rule turned around: whatever it
        matches is known and fine, so it is not reported. Without it the only
        way to quieten a legitimate match was to delete the rule that caught
        it, which also blinded it to everything else in its range."""
        rules: List[WatchRule] = []
        errors: List[str] = []
        notes: List[str] = []
        lists: Dict[int, Blocklist] = {}
        for lineno, raw in enumerate((text or "").splitlines(), start=1):
            line = raw.split("#", 1)[0].strip()
            if not line:
                continue
            parts = line.split()
            allow = parts[0].lower() == ALLOW
            if allow:
                parts = parts[1:]
                if not parts:
                    errors.append(f"line {lineno}: allow rule has no kind")
                    continue
            kind = parts[0].lower()
            if kind not in RULE_KINDS:
                errors.append(f"line {lineno}: unknown rule kind {parts[0]!r}")
                continue
            if len(parts) < 2:
                errors.append(f"line {lineno}: {kind} rule has no value")
                continue
            value = parts[1]
            if kind == "cidr":
                try:
                    ipaddress.ip_network(value, strict=False)
                except ValueError:
                    errors.append(f"line {lineno}: {value!r} is not a network")
                    continue
            if kind == "port":
                try:
                    int(value)
                except ValueError:
                    errors.append(f"line {lineno}: {value!r} is not a port")
                    continue
            if kind == "include":
                path = os.path.expanduser(value)
                if not os.path.isabs(path):
                    path = os.path.join(base_dir or os.getcwd(), path)
                try:
                    bl = load_blocklist(path)
                except (OSError, UnicodeError) as e:
                    errors.append(f"line {lineno}: include {value}: {e.strerror or e}")
                    continue
                lists[len(rules)] = bl
                note = f"line {lineno}: {os.path.basename(path)}: {bl.entries} network(s)"
                if bl.skipped:
                    note += f", {bl.skipped} unparseable line(s) skipped"
                notes.append(note)
            rules.append(WatchRule(kind, value, " ".join(parts[2:]).strip(), allow))
        rs = cls(rules)
        rs.errors = errors
        rs.notes = notes
        rs._lists = lists
        return rs

    @classmethod
    def load(cls, path: str, required: bool = False) -> "RuleSet":
        try:
            with open(path, encoding="utf-8") as f:
                return cls.parse(f.read(), base_dir=os.path.dirname(os.path.abspath(path)))
        except FileNotFoundError as e:
            rs = cls()
            if required:
                rs.errors = [f"{path}: {e}"]
            return rs
        except (OSError, UnicodeError) as e:
            rs = cls()
            rs.errors = [f"{path}: {e}"]
            return rs

    def _hits(self, point: dict, allow: bool) -> List[str]:
        """Labels of every rule of one polarity this contact trips, in file order."""
        hits: List[str] = []
        ip = str(point.get("ip", ""))
        port = str(point.get("port", ""))
        asn = str(point.get("asn", "")).upper()
        country = str(point.get("country", "")).upper()
        process = str(point.get("process", "")).lower()
        # `host` rules match the PTR name and the name the program looked up
        host = " ".join(str(point.get(k, "") or "") for k in ("host", "domain")).lower().strip()

        parsed = None
        try:
            parsed = ipaddress.ip_address(ip)
        except ValueError:
            pass

        for idx, rule in enumerate(self.rules):
            if rule.allow != allow:
                continue
            val = rule.value
            hit = False
            if rule.kind == "cidr":
                net = self._nets.get(idx)
                hit = (parsed is not None and net is not None
                       and parsed.version == net.version and parsed in net)
            elif rule.kind == "port":
                hit = port == str(int(val)) if val.isdigit() else False
            elif rule.kind == "asn":
                hit = val.upper() in asn and bool(asn)
            elif rule.kind == "country":
                hit = bool(country) and country == val.upper()
            elif rule.kind == "process":
                hit = bool(process) and val.lower() in process
            elif rule.kind == "host":
                hit = bool(host) and val.lower() in host
            elif rule.kind == "include":
                bl = self._lists.get(idx)
                hit = bl is not None and bl.contains(parsed)
            if hit:
                hits.append(rule.describe())
        return hits

    def allowed(self, point: dict) -> List[str]:
        """Labels of every allow rule this contact matches ([] if none)."""
        if not self.allow_count:
            return []
        return self._hits(point, allow=True)

    def match(self, point: dict) -> List[str]:
        """Labels of every watch rule this contact trips, in file order —
        or nothing at all when an allow rule covers it. Every caller (the
        table, the tree, the timeline, --watch, exports) goes through here,
        so an allow rule means the same thing everywhere."""
        hits = self._hits(point, allow=False)
        if hits and self.allowed(point):
            return []
        return hits

    @staticmethod
    def suppressible(label: str) -> bool:
        """Can an allow rule silence this behavioural observation?

        Everything except a known program running from a binary it never
        used: that is impersonation, and `allow process sshd` would be
        exactly the rule an impersonator benefits from. Binary integrity
        flags (memfd, deleted, /tmp) are never passed through here at all.

        A shell under a network service is the same kind of signal: the rule
        that would silence it (`allow process curl`, `allow process nginx`)
        is written for some other reason, and a web shell would ride on it."""
        label = str(label)
        return "NEW BINARY FOR" not in label and not label.startswith("SHELL UNDER")

    def filter_observations(self, point: dict, labels: List[str]) -> List[str]:
        """The behavioural labels that survive this contact's allow rules."""
        if not labels or not self.allowed(point):
            return list(labels or [])
        return [lbl for lbl in labels if not self.suppressible(lbl)]


FIREWALL_SYNTAXES = ("nftables", "iptables", "ufw")


def firewall_rule(syntax: str, ip: str, port: int = 0, proto: str = "tcp") -> str:
    """A drop rule for one endpoint, as text.

    Generated, never applied — this tool reports and does not touch the
    network, and the gap between "here is the rule" and "I ran it for you"
    is the whole disclaimer. What it saves is getting the address family and
    the flag order right at the moment you have already decided.

    Returns "" for an address that will not parse, rather than emitting a
    rule built around a typo."""
    try:
        addr = ipaddress.ip_address(normalize_ip(ip))
    except ValueError:
        return ""
    v6 = addr.version == 6
    transport = "udp" if str(proto).lower() == "udp" else "tcp"
    port = int(port or 0)
    if syntax == "nftables":
        family = "ip6" if v6 else "ip"
        dport = f" {transport} dport {port}" if port else ""
        return (f"nft add rule inet filter output {family} daddr {addr}"
                f"{dport} counter drop")
    if syntax == "iptables":
        binary = "ip6tables" if v6 else "iptables"
        dport = f" --dport {port}" if port else ""
        return (f"{binary} -A OUTPUT -p {transport} -d {addr}{dport} -j DROP")
    if syntax == "ufw":
        if port:
            return f"ufw deny out to {addr} port {port} proto {transport}"
        return f"ufw deny out to {addr}"
    return ""


def config_dir() -> str:
    """Where QSettings(IniFormat, UserScope, "blackice", ...) keeps its file,
    computed without Qt so headless runs and the GUI agree on one folder."""
    if sys.platform.startswith("win"):
        base = os.environ.get("APPDATA") or os.path.expanduser("~")
    else:
        base = os.environ.get("XDG_CONFIG_HOME") or os.path.join(os.path.expanduser("~"), ".config")
    return os.path.join(base, "blackice")


def default_watchlist_path() -> str:
    return os.path.join(config_dir(), "watchlist.txt")


WATCHLIST_TEMPLATE = """# BLACK ICE watchlist — one rule per line, # starts a comment.
#
#   kind      value              label (optional, shown in the FLAGS column)
#   ------------------------------------------------------------------------
#   cidr      185.220.100.0/22   TOR EXIT RANGE
#   port      3389               RDP
#   asn       AS13335            CLOUDFLARE
#   country   RU
#   process   nc
#   host      .example.com
#   include   firehol_level1.netset   FIREHOL L1
#
# Prefix any rule with `allow` to mark what it matches as known and fine —
# no watchlist hit, no behavioural observation, no beacon report:
#
#   allow     cidr 10.20.0.0/16      OFFICE VPN
#   allow     process syncthing
#
# Binary integrity flags and NEW BINARY observations are never suppressed.
#
# `include` reads a local file of IPs/CIDRs (one per line, # or ; comments),
# relative to this folder. Download and refresh it yourself; this app never
# does.
#
# Nothing here is shipped as a threat feed: these are your rules, and the app
# never fetches or updates them.
"""
