"""Formatting, address classification and listener helpers."""
import ipaddress
import os
import sys
import time
from typing import Dict, List, Optional, Tuple




def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def human_bps(bps: float) -> str:
    units = ["b/s", "Kb/s", "Mb/s", "Gb/s", "Tb/s"]
    v = float(bps)
    for u in units:
        if v < 1000.0:
            return f"{v:,.1f} {u}"
        v /= 1000.0
    return f"{v:,.1f} Pb/s"


def human_duration(seconds: float) -> str:
    """A span of watching, in the largest unit that keeps it readable."""
    s = max(0.0, float(seconds or 0.0))
    if s < 60:
        return f"{s:.0f}s"
    if s < 3600:
        return f"{s / 60:.0f}m"
    if s < 86400:
        return f"{s / 3600:.1f}h"
    return f"{s / 86400:.1f}d"


def human_bytes(n: float) -> str:
    units = ["B", "KB", "MB", "GB", "TB", "PB"]
    v = float(n)
    for u in units:
        if v < 1024.0:
            return f"{v:,.1f} {u}"
        v /= 1024.0
    return f"{v:,.1f} EB"


_PORT_SERVICES: Dict[int, str] = {
    20: "FTP-DATA", 21: "FTP", 22: "SSH", 23: "TELNET",
    25: "SMTP", 53: "DNS", 67: "DHCP", 68: "DHCP",
    80: "HTTP", 110: "POP3", 119: "NNTP", 123: "NTP",
    143: "IMAP", 161: "SNMP", 194: "IRC", 443: "HTTPS",
    445: "SMB", 465: "SMTPS", 587: "SMTP-SUB", 636: "LDAPS",
    993: "IMAPS", 995: "POP3S", 1194: "OPENVPN", 1433: "MSSQL",
    1723: "PPTP", 3306: "MYSQL", 3389: "RDP", 5432: "PGSQL",
    5900: "VNC", 6379: "REDIS", 6667: "IRC", 6881: "TORRENT",
    8080: "HTTP-ALT", 8443: "HTTPS-ALT", 9200: "ELASTIC",
    27017: "MONGODB", 51820: "WIREGUARD",
}


def port_service(port: int) -> str:
    return _PORT_SERVICES.get(port, "")


def normalize_ip(ip: str) -> str:
    if ip.startswith("::ffff:"):
        return ip.split("::ffff:", 1)[1]
    return ip


def is_privateish(ip: str) -> bool:
    try:
        addr = ipaddress.ip_address(ip)
        return (
            addr.is_private
            or addr.is_loopback
            or addr.is_link_local
            or addr.is_multicast
            or addr.is_reserved
        )
    except Exception:
        return True


_LOOPBACK_NICS = {"lo", "lo0", "lo1", "loopback"}


def is_loopback_nic(name: str) -> bool:
    """True for loopback interfaces. Their traffic is counted on both RX and
    TX of the same NIC, so including them in the aggregate double-counts
    localhost bytes as if they were real network throughput."""
    n = (name or "").strip().lower()
    return n in _LOOPBACK_NICS or "loopback" in n


def is_loopback_ip(ip: str) -> bool:
    try:
        return ipaddress.ip_address(ip).is_loopback
    except ValueError:
        return False


def ip_sort_key(ip: str) -> Tuple[int, int]:
    """Sortable key for an IP column: IPv4 before IPv6, then numeric order.
    Unparseable strings sort last."""
    try:
        addr = ipaddress.ip_address(ip)
        return (addr.version, int(addr))
    except Exception:
        return (99, 0)


_VIRTUAL_NIC_PREFIXES = (
    "docker", "veth", "br-", "virbr", "vmnet", "vboxnet", "tun", "tap",
    "wg", "cni", "flannel", "cali", "kube", "podman", "lxc", "lxd", "zt",
)


def is_virtual_nic(name: str) -> bool:
    """True for container/VM/tunnel interfaces whose bytes are usually also
    counted on the physical NIC they ride over. Including them in an aggregate
    double-counts the same packets, so the dashboard can hide them — the
    heuristic is name-based and therefore the user's call, not the app's."""
    n = (name or "").strip().lower()
    if not n or is_loopback_nic(n):
        return False
    return n.startswith(_VIRTUAL_NIC_PREFIXES)


EXPOSURE_WORLD = "WORLD"


EXPOSURE_LAN = "LAN"


EXPOSURE_LOCAL = "LOCAL"


EXPOSURE_UNKNOWN = "?"


def exposure_class(ip: str) -> str:
    """How far a listening socket can be reached from.

    A wildcard bind (0.0.0.0 / ::) accepts from every interface the host has,
    so it is the one worth shouting about; a loopback bind cannot be reached
    off the machine at all."""
    addr = (ip or "").strip()
    if addr in ("", "*"):
        return EXPOSURE_WORLD
    addr = normalize_ip(addr)
    try:
        parsed = ipaddress.ip_address(addr)
    except ValueError:
        return EXPOSURE_UNKNOWN
    if parsed.is_unspecified:
        return EXPOSURE_WORLD
    if parsed.is_loopback:
        return EXPOSURE_LOCAL
    if parsed.is_link_local or parsed.is_private:
        return EXPOSURE_LAN
    return EXPOSURE_WORLD


# Ports that are a problem specifically when they answer the whole world.
_SENSITIVE_PORTS = {
    22: "remote shell", 23: "cleartext login", 445: "file sharing",
    3389: "remote desktop", 5900: "remote desktop", 3306: "database",
    5432: "database", 6379: "database (often unauthenticated)",
    9200: "search cluster", 27017: "database (often unauthenticated)",
    2375: "docker daemon (root-equivalent)", 2376: "docker daemon",
    11211: "memcached (amplification)",
}


def listener_risk(port: int, exposure: str) -> str:
    """A short note for a listening socket, or "" when there is nothing to say.
    Only wildcard binds are flagged: the same port on 127.0.0.1 is normal."""
    if exposure != EXPOSURE_WORLD:
        return ""
    note = _SENSITIVE_PORTS.get(int(port), "")
    if note:
        return note.upper()
    return ""


_CSV_INJECTION_PREFIXES = ("=", "+", "-", "@", "\t", "\r")


def csv_safe(value) -> str:
    """Defuse a spreadsheet formula before it reaches a CSV cell.

    Almost everything exported here is attacker-influenced: a PTR record, a
    GeoIP organisation string and a process name all arrive from outside and
    all land in a file somebody opens in Excel or LibreOffice, where a leading
    '=' is a formula, not text. Prefixing an apostrophe is the standard
    neutralisation and leaves the value readable."""
    text = "" if value is None else str(value)
    if text.startswith(_CSV_INJECTION_PREFIXES):
        return "'" + text
    return text


_PORT_RANGE_PATH = "/proc/sys/net/ipv4/ip_local_port_range"


_DEFAULT_PORT_RANGE = (32768, 60999)


_port_range_cache: Optional[Tuple[int, int]] = None


def local_port_range() -> Tuple[int, int]:
    """The kernel's ephemeral port range, as the kernel reports it."""
    global _port_range_cache
    if _port_range_cache is None:
        try:
            with open(_PORT_RANGE_PATH, encoding="utf-8") as f:
                lo, hi = (int(x) for x in f.read().split()[:2])
            _port_range_cache = (lo, hi) if lo <= hi else _DEFAULT_PORT_RANGE
        except (OSError, ValueError):
            _port_range_cache = _DEFAULT_PORT_RANGE
    return _port_range_cache


def is_ephemeral_port(port) -> bool:
    lo, hi = local_port_range()
    try:
        return lo <= int(port) <= hi
    except (TypeError, ValueError):
        return False


def is_notable_listener(listener: dict) -> bool:
    """Is a socket appearing or vanishing worth telling the user about?

    A client making outbound connections constantly opens and closes sockets
    on ephemeral ports — syncthing alone churns several a minute. Those are
    not changes in attack surface, and an alert channel that cries wolf every
    ten seconds is one nobody reads. They stay in the LISTEN inventory, which
    is meant to be the complete `ss -ltun` picture; they just do not ring a
    bell. A port carrying a known service name or a sensitive note is always
    notable, so a WireGuard endpoint high in the ephemeral range still
    announces itself."""
    port = int(listener.get("port", 0) or 0)
    if listener.get("note") or port_service(port):
        return True
    return not is_ephemeral_port(port)


def listener_key(listener: dict) -> str:
    return f"{listener.get('proto')}:{listener.get('ip')}:{listener.get('port')}"


def listener_diff(previous: Optional[Dict[str, dict]],
                  current: Dict[str, dict]) -> Tuple[List[dict], List[dict]]:
    """(opened, closed) between two listening-socket inventories.

    `previous` of None means there is no earlier photograph to compare
    against, so nothing opened — the sockets already up when the app started
    are the baseline, not ninety-eight ports springing open at once."""
    if previous is None:
        return [], []
    opened = [current[k] for k in sorted(set(current) - set(previous))]
    closed = [previous[k] for k in sorted(set(previous) - set(current))]
    return opened, closed


def describe_listener(listener: dict) -> str:
    """One line for a socket, for the event log and the alert banner."""
    proto = str(listener.get("proto", "")).upper()
    port = int(listener.get("port", 0))
    svc = port_service(port)
    where = f"{listener.get('ip', '')}:{port}"
    process = str(listener.get("process", "") or "")
    pid = int(listener.get("pid", 0) or 0)
    bits = [f"{proto} {where}"]
    if svc:
        bits.append(f"({svc})")
    if process:
        bits.append(f"[{process}{f'/{pid}' if pid else ''}]")
    bits.append(str(listener.get("exposure", EXPOSURE_UNKNOWN)))
    note = str(listener.get("note", "") or "")
    if note:
        bits.append(f"· {note}")
    return " ".join(bits)


def _stamp(ts: float) -> str:
    """Absolute local time — history spans days, so H:M:S alone would lie."""
    try:
        return time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(float(ts)))
    except (TypeError, ValueError, OSError):
        return ""


def rollup_counts(rows: List[dict], field: str, limit: int = 8) -> List[Tuple[str, int]]:
    """Top `limit` values of `field` by row count, ties broken alphabetically
    so the panel does not reshuffle between equal entries every refresh."""
    counter: Dict[str, int] = {}
    for row in rows:
        val = str(row.get(field, "") or "").strip()
        if not val:
            continue
        counter[val] = counter.get(val, 0) + 1
    ordered = sorted(counter.items(), key=lambda kv: (-kv[1], kv[0]))
    return ordered[:limit]


def build_snapshot(prev: dict, now: dict, dt: float, hide_virtual: bool = False) -> dict:
    """Per-NIC rates plus the aggregate under "_totals". Loopback NICs are
    reported individually but kept out of the aggregate; container/VM
    interfaces optionally too, since their bytes are usually also counted on
    the physical NIC underneath."""
    snap: Dict[str, dict] = {}
    total_rx_bps = 0.0
    total_tx_bps = 0.0

    for nic, cnt in now.items():
        p = prev.get(nic)
        if p is None:
            continue
        rx_bps = max(0.0, (cnt.bytes_recv - p.bytes_recv) * 8.0 / dt)
        tx_bps = max(0.0, (cnt.bytes_sent - p.bytes_sent) * 8.0 / dt)
        snap[nic] = {
            "rx_bps": rx_bps,
            "tx_bps": tx_bps,
            "rx_total": cnt.bytes_recv,
            "tx_total": cnt.bytes_sent,
            "pkts_in": cnt.packets_recv,
            "pkts_out": cnt.packets_sent,
        }
        snap[nic]["virtual"] = is_virtual_nic(nic)
        if is_loopback_nic(nic):
            continue
        if hide_virtual and is_virtual_nic(nic):
            continue
        total_rx_bps += rx_bps
        total_tx_bps += tx_bps

    snap["_totals"] = {"rx_bps": total_rx_bps, "tx_bps": total_tx_bps}
    return snap


def resource_path(*names: str) -> Optional[str]:
    """Locate a bundled resource across dev, PyInstaller and installed layouts."""
    bases = [
        getattr(sys, "_MEIPASS", ""),
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
        os.path.dirname(os.path.abspath(sys.executable)),
        "/usr/lib/blackice_traffic",
        "/usr/share/blackice_traffic",
        os.path.expanduser("~/.local/share/blackice_traffic"),
        os.getcwd(),
    ]
    for base in bases:
        if not base:
            continue
        for name in names:
            for cand in (os.path.join(base, name), os.path.join(base, "resources", name)):
                if os.path.exists(cand):
                    return cand
    return None


def line_buffered(command):
    """Prefix `stdbuf -oL` when available: into a pipe, ss and resolvectl
    block-buffer their output, so events would arrive kilobytes late."""
    import shutil
    command = list(command)
    stdbuf = shutil.which("stdbuf")
    return [stdbuf, "-oL"] + command if stdbuf else command
