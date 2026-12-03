"""Address, port and interface classification."""
import ipaddress
from typing import Dict, Optional, Tuple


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
