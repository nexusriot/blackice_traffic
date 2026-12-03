"""Human-readable numbers, times and CSV-safe text."""
import time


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


def _stamp(ts: float) -> str:
    """Absolute local time — history spans days, so H:M:S alone would lie."""
    try:
        return time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(float(ts)))
    except (TypeError, ValueError, OSError):
        return ""
