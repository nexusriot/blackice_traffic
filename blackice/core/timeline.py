"""Turning recorded socket lifetimes into timeline lanes and map replay frames.

Pure data: the HISTORY timeline and the MAP replay draw what these return,
and the tests check them without a display.
"""
from typing import Dict, Iterable, List, Optional, Tuple

#: (label, seconds) choices offered by the timeline and the replay
WINDOWS: Tuple[Tuple[str, int], ...] = (
    ("1H", 3600), ("6H", 6 * 3600), ("24H", 86400), ("7D", 7 * 86400), ("30D", 30 * 86400))

UNKNOWN_PROCESS = "(unattributed)"


def lifetime(row: dict, now: Optional[float] = None) -> Tuple[float, float]:
    """(start, end) of one recorded lifetime. A socket never seen closing ends
    at its last observation — we do not invent a close time."""
    first, last = row.get("first_seen"), row.get("last_seen")
    start = float(first if first is not None else (last if last is not None else 0.0))
    closed = row.get("closed_at")
    end = float(closed) if closed is not None else float(last if last is not None else start)
    return start, max(start, end)


def lane_key(row: dict, by: str = "process") -> str:
    if by == "executable":
        return str(row.get("executable") or row.get("process") or UNKNOWN_PROCESS)
    if by == "asn":
        return str(row.get("asn") or row.get("location") or "(no network data)")
    return str(row.get("process") or UNKNOWN_PROCESS)


def build_lanes(rows: Iterable[dict], start: float, end: float, by: str = "process",
                max_lanes: int = 60) -> List[dict]:
    """[{label, bars: [(t0, t1, row)], count, first}] busiest lane first.

    Lifetimes are clipped to [start, end]; anything outside is dropped. When
    there are more groups than max_lanes the quietest ones are folded into a
    single "(N more)" lane so nothing silently disappears off the bottom."""
    lanes: Dict[str, dict] = {}
    for row in rows:
        t0, t1 = lifetime(row)
        if t1 < start or t0 > end:
            continue
        label = lane_key(row, by)
        lane = lanes.setdefault(label, {"label": label, "bars": [], "count": 0, "first": t0})
        lane["bars"].append((max(t0, start), min(t1, end), row))
        lane["count"] += 1
        lane["first"] = min(lane["first"], t0)
    ordered = sorted(lanes.values(), key=lambda l: (-l["count"], l["label"].lower()))
    if len(ordered) > max_lanes:
        keep, rest = ordered[:max_lanes - 1], ordered[max_lanes - 1:]
        merged = {"label": f"({len(rest)} more)", "bars": [], "count": 0,
                  "first": min(l["first"] for l in rest)}
        for lane in rest:
            merged["bars"].extend(lane["bars"])
            merged["count"] += lane["count"]
        ordered = keep + [merged]
    for lane in ordered:
        lane["bars"].sort(key=lambda b: b[0])
    return ordered


def has_coordinates(row: dict) -> bool:
    lat = float(row.get("lat") or 0.0)
    lon = float(row.get("lon") or 0.0)
    return not (abs(lat) < 1e-6 and abs(lon) < 1e-6)


def replay_frame(rows: Iterable[dict], t: float, trail: float = 0.0) -> List[dict]:
    """Endpoints live at moment t, plus those that closed within `trail`
    seconds before it (with "fade" growing from 0 to 1 as they age out).

    One entry per endpoint; several lifetimes to the same address count up
    in "lifetimes". Only rows with coordinates — the map has nowhere to put the
    rest, and placing them at (0, 0) would be a lie."""
    out: Dict[str, dict] = {}
    for row in rows:
        if not has_coordinates(row):
            continue
        t0, t1 = lifetime(row)
        if t0 > t:
            continue
        if t1 >= t:
            fade = 0.0
        elif trail > 0 and t - t1 <= trail:
            fade = (t - t1) / trail
        else:
            continue
        key = f"{row.get('proto')}:{row.get('ip')}:{row.get('port')}"
        point = out.get(key)
        if point is None:
            point = out[key] = dict(row, fade=fade, lifetimes=1)
        else:
            point["lifetimes"] += 1
            point["fade"] = min(point["fade"], fade)
    return sorted(out.values(), key=lambda p: -p["fade"])  # freshest drawn last


def density(rows: Iterable[dict], start: float, end: float) -> List[dict]:
    """Every endpoint contacted during [start, end] with how many lifetimes
    it had — the whole window at once, for a heat view."""
    out: Dict[str, dict] = {}
    for row in rows:
        if not has_coordinates(row):
            continue
        t0, t1 = lifetime(row)
        if t1 < start or t0 > end:
            continue
        key = f"{row.get('proto')}:{row.get('ip')}:{row.get('port')}"
        point = out.get(key)
        if point is None:
            out[key] = dict(row, fade=0.0, lifetimes=1)
        else:
            point["lifetimes"] += 1
    return sorted(out.values(), key=lambda p: p["lifetimes"])


def nice_ticks(start: float, end: float, target: int = 8) -> List[float]:
    """Round tick positions (epoch seconds, local-time aligned for >= 1h
    steps is not attempted: UTC-aligned minutes/hours are fine on an axis
    that also prints the time)."""
    span = max(1.0, end - start)
    steps = (60, 300, 600, 1800, 3600, 3 * 3600, 6 * 3600, 12 * 3600, 86400, 2 * 86400, 7 * 86400)
    step = next((s for s in steps if span / s <= target), steps[-1])
    first = (int(start) // step + 1) * step
    return [float(t) for t in range(first, int(end) + 1, step)]
