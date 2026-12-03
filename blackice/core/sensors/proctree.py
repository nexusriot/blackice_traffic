"""Process tree: socket owners arranged under the processes that started them.

A flat table answers "which program talks to X". The tree answers the
question that matters when the answer is odd: *who launched it* — a shell
under a web server, a downloader under an office suite, a `curl` whose
parent is a cron job nobody remembers writing.
"""
from typing import Dict, Iterable, List, Optional

#: pseudo-pid for sockets the kernel would not attribute to us
UNATTRIBUTED_PID = 0
UNATTRIBUTED_NAME = "(other users)"


def _node(pid: int, info: Optional[dict]) -> dict:
    info = info or {}
    return {
        "pid": pid,
        "name": info.get("name", "") or (UNATTRIBUTED_NAME if pid == UNATTRIBUTED_PID else f"pid {pid}"),
        "ppid": int(info.get("ppid", 0) or 0),
        "user": info.get("user", ""),
        "executable": info.get("executable", ""),
        "cmdline": info.get("cmdline", ""),
        "started": float(info.get("started", 0.0) or 0.0),
        "exe_flags": list(info.get("exe_flags") or []),
        "children": [],
        "sockets": [],
        "listeners": [],
        # filled by _count(): sockets in this node and everything below it
        "total_sockets": 0,
        "total_listeners": 0,
    }


def build_process_tree(processes: Dict[int, dict], sockets: Iterable[dict],
                       listeners: Iterable[dict] = ()) -> List[dict]:
    """Roots of the forest, children sorted by name then pid.

    `processes` is SocketScanner.process_table; `sockets` are current
    lifecycle rows (closed ones are ignored), `listeners` the listening set.
    A socket whose owner is unknown (pid 0, or a process that exited between
    the socket read and the /proc read) is filed under a single
    "(other users)" root rather than dropped: what we cannot attribute is
    still part of the picture."""
    nodes: Dict[int, dict] = {pid: _node(pid, info) for pid, info in (processes or {}).items()}

    def owner(pid) -> dict:
        pid = int(pid or 0)
        if pid not in nodes:
            pid = UNATTRIBUTED_PID
            if pid not in nodes:
                nodes[pid] = _node(pid, None)
        return nodes[pid]

    for sock in sockets or ():
        if sock.get("lifecycle") == "closed":
            continue
        owner(sock.get("pid"))["sockets"].append(sock)
    for listener in listeners or ():
        owner(listener.get("pid"))["listeners"].append(listener)

    roots: List[dict] = []
    for pid, node in nodes.items():
        # ppid 0 is "no parent" (init, kthreadd) — not the pseudo-node that
        # shares the number.
        ppid = node["ppid"]
        parent = nodes.get(ppid) if ppid not in (pid, UNATTRIBUTED_PID) else None
        if parent is not None and pid != UNATTRIBUTED_PID:
            parent["children"].append(node)
        else:
            roots.append(node)

    def order(items: List[dict]):
        items.sort(key=lambda n: (n["pid"] == UNATTRIBUTED_PID, n["name"].lower(), n["pid"]))
        for item in items:
            order(item["children"])
            item["sockets"].sort(key=lambda s: (str(s.get("ip", "")), int(s.get("port", 0) or 0)))
            item["listeners"].sort(key=lambda s: (int(s.get("port", 0) or 0), str(s.get("proto", ""))))

    def count(node: dict):
        node["total_sockets"] = len(node["sockets"])
        node["total_listeners"] = len(node["listeners"])
        for child in node["children"]:
            count(child)
            node["total_sockets"] += child["total_sockets"]
            node["total_listeners"] += child["total_listeners"]

    order(roots)
    for root in roots:
        count(root)
    # Ancestors that own nothing and lead to nothing are noise; with the
    # table built from socket owners upward there should be none, but a pid
    # recycled mid-scan can leave one behind.
    return [r for r in roots if r["total_sockets"] or r["total_listeners"]]


def walk(nodes: List[dict], depth: int = 0):
    """(depth, node) pairs in display order."""
    for node in nodes:
        yield depth, node
        yield from walk(node["children"], depth + 1)


def ancestry(processes: Dict[int, dict], pid: int, limit: int = 32) -> List[dict]:
    """[pid, parent, grandparent, ...] as far as the table goes."""
    chain: List[dict] = []
    seen = set()
    while pid and pid in processes and pid not in seen and len(chain) < limit:
        seen.add(pid)
        chain.append(processes[pid])
        pid = int(processes[pid].get("ppid", 0) or 0)
    return chain
