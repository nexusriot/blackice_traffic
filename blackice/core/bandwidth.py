"""Per-interface rates from two psutil counter snapshots."""
from typing import Dict

from blackice.util.net import is_loopback_nic, is_virtual_nic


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
