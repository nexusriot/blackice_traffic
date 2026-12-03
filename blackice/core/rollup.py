"""Top-N counts for the STATS panels."""
from typing import Dict, List, Tuple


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
