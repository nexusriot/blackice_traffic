"""This host's listening sockets: exposure, risk and what changed."""
import ipaddress
from typing import Dict, List, Optional, Tuple

from blackice.util.net import is_ephemeral_port, normalize_ip, port_service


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
