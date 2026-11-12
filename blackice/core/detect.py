"""Detectors: beacons, per-process baseline, binary integrity, socket health."""
import collections
import math
import os
import re
import time
from typing import Dict, List, Optional, Tuple


from blackice.core.util import is_privateish


class BeaconDetector:
    """Spot endpoints that are contacted on a metronome.

    Malware that phones home does it on a timer, and regularity is the thing
    about it that is hard to hide. This measures the interval between sightings
    of an endpoint and reports its period and jitter — a measurement, not a
    verdict, because a software updater polling every ten minutes looks exactly
    the same and only the user knows which is which.

    Only newly observed sockets feed the detector; persistent sockets and
    the initial snapshot are excluded. Connections shorter than the polling
    interval and reconnects reusing the same tuple between scans are invisible.
    MIN_PERIOD keeps very short application bursts out of the report."""

    MIN_EVENTS = 7
    MAX_EVENTS = 64
    MIN_PERIOD = 45.0
    MAX_JITTER_RATIO = 0.15
    MAX_TRACKED = 4000

    def __init__(self):
        self._events: "collections.OrderedDict[str, collections.deque]" = \
            collections.OrderedDict()

    def observe(self, key: str, ts: float):
        series = self._events.get(key)
        if series is None:
            if len(self._events) >= self.MAX_TRACKED:
                self._events.popitem(last=False)
            series = self._events[key] = collections.deque(maxlen=self.MAX_EVENTS)
        elif series and ts - series[-1] <= 0:
            return
        series.append(float(ts))
        self._events.move_to_end(key)

    def verdict(self, key: str) -> Optional[dict]:
        """{period, jitter, samples} when this endpoint keeps a rhythm."""
        series = self._events.get(key)
        if series is None or len(series) < self.MIN_EVENTS:
            return None
        gaps = [b - a for a, b in zip(series, list(series)[1:])]
        if not gaps:
            return None
        mean = sum(gaps) / len(gaps)
        if mean < self.MIN_PERIOD:
            return None
        variance = sum((g - mean) ** 2 for g in gaps) / len(gaps)
        jitter = math.sqrt(variance)
        if jitter > mean * self.MAX_JITTER_RATIO:
            return None
        return {"period": mean, "jitter": jitter, "samples": len(series)}

    @staticmethod
    def describe(verdict: dict) -> str:
        return (f"BEACON ~{verdict['period']:.0f}s ±{verdict['jitter']:.0f}s"
                f" ×{verdict['samples']}")

    def beacons(self) -> List[Tuple[str, dict]]:
        found = ((key, self.verdict(key)) for key in self._events)
        return [(k, v) for k, v in found if v]


#: Version- or run-specific path segments that change on an ordinary update
#: and must not make a known program look like a new binary.
_EXE_VOLATILE = (
    (re.compile(r"^/snap/([^/]+)/[^/]+/"), r"/snap/\1/*/"),
    (re.compile(r"^/nix/store/[a-z0-9]{32}-"), "/nix/store/*-"),
    (re.compile(r"^/tmp/\.mount_[^/]+/"), "/tmp/.mount_*/"),
)


def normalize_executable(path) -> str:
    """A binary's identity for the baseline: the path, minus the kernel's
    "(deleted)" marker and minus the snap revision / nix hash / AppImage
    mount name that change every update or every run."""
    path = str(path or "").strip()
    if path.endswith(_DELETED_SUFFIX):
        path = path[:-len(_DELETED_SUFFIX)]
    for pattern, replacement in _EXE_VOLATILE:
        path = pattern.sub(replacement, path, count=1)
    return path


_DELETED_SUFFIX = " (deleted)"


#: tmpfs and world-writable scratch space: anything may write here, nothing
#: installed runs from here.
_SCRATCH_DIRS = ("/tmp", "/var/tmp", "/dev/shm", "/run/shm")


EXE_FLAG_MEMFD = "EXE IN MEMORY (memfd)"


EXE_FLAG_DELETED = "EXE DELETED"


def _appimage_mount(path: str, ismount) -> bool:
    """True for a binary inside a live AppImage FUSE mount (/tmp/.mount_X/).
    Checked against the mount table, not the name: a plain directory called
    .mount_anything is just another file in /tmp."""
    match = re.match(r"^(/tmp/\.mount_[^/]+)/", path)
    return bool(match) and bool(ismount(match.group(1)))


def executable_flags(link: str, exists=os.path.exists,
                     ismount=os.path.ismount) -> List[str]:
    """What is wrong with where a process runs from, given the raw
    /proc/<pid>/exe link text. Empty for anything ordinary or unknown.

    Three things installed software never does and implants commonly do:
    run from an anonymous memory file (fileless execution), run from a binary
    that has been removed from disk, and run out of world-writable scratch
    space. A binary *replaced* on disk — a package upgrade while the program
    is still running — is not flagged: something is at that path again, and
    every desktop has a few of those after an update."""
    link = str(link or "")
    if not link:
        return []
    deleted = link.endswith(_DELETED_SUFFIX)
    path = link[:-len(_DELETED_SUFFIX)] if deleted else link
    if path.startswith("/memfd:"):
        return [EXE_FLAG_MEMFD]
    flags: List[str] = []
    if deleted and not exists(path):
        flags.append(EXE_FLAG_DELETED)
    for root in _SCRATCH_DIRS:
        if path.startswith(root + "/"):
            if not _appimage_mount(path, ismount):
                flags.append(f"EXE IN {root}")
            break
    return flags


def read_exe_link(pid) -> str:
    """Raw /proc/<pid>/exe text. psutil strips the "(deleted)" marker, which
    is precisely the part executable_flags() needs."""
    if not pid:
        return ""
    try:
        return os.readlink(f"/proc/{int(pid)}/exe")
    except (OSError, ValueError):
        return ""


class ProcessBaseline:
    """What each program on this machine normally talks to.

    The NEW flag asks "has this host ever contacted this address", which goes
    quiet within a day or two of ordinary use. This asks a sharper question:
    has *this program* ever talked to this network before. A browser reaching
    a new CDN is unremarkable; sshd reaching an ASN it has never used is not,
    and the global flag cannot tell those apart.

    Built from the history database alone — the user's own machine, their own
    record, checkable offline. Exactly the ground the watchlist stands on, and
    the reason this is possible without shipping a threat feed that would be
    stale the day it left."""

    #: below this many recorded contacts a process has no habits to deviate from
    MIN_OBSERVATIONS = 20
    MAX_VALUES = 256

    def __init__(self, profiles: Optional[Dict[str, dict]] = None):
        self.profiles: Dict[str, dict] = profiles or {}

    def __len__(self) -> int:
        return len(self.profiles)

    @staticmethod
    def asn_number(asn: str) -> str:
        """"AS13335 CLOUDFLARE" -> "AS13335". The organisation string is
        editorial and changes; the number is the identity."""
        token = str(asn or "").strip().split(" ", 1)[0].upper()
        return token if token.startswith("AS") else ""

    def knows(self, process: str) -> bool:
        profile = self.profiles.get(str(process or ""))
        return bool(profile) and profile.get("hits", 0) >= self.MIN_OBSERVATIONS

    def judge(self, point: dict) -> List[str]:
        """Labels for whatever this contact does that its process never has."""
        process = str(point.get("process", "") or "")
        if not self.knows(process):
            return []
        ip = str(point.get("ip", ""))
        if is_privateish(ip):
            return []  # the LAN is not a behavioural signal
        profile = self.profiles[process]
        hits: List[str] = []
        asn = self.asn_number(point.get("asn", ""))
        if asn and asn not in profile["asn"]:
            hits.append(f"{asn} NEW FOR {process}")
        country = str(point.get("country", "") or "").upper()
        if country and country not in profile["country"]:
            hits.append(f"{country} NEW FOR {process}")
        # The process name is whatever the program says it is. The binary
        # behind it is not: a known name running from a path it has never
        # run from is the impersonation the name-only baseline waved through.
        known_exes = profile.get("exe") or set()
        exe = normalize_executable(point.get("executable", ""))
        if exe and known_exes and exe not in known_exes:
            hits.append(f"{exe} NEW BINARY FOR {process}")
        return hits


class SocketHealthMonitor:
    """Make the socket-state histogram say something.

    state_color() already explains why these two states matter — a pile of
    CLOSE_WAIT is a process leaking sockets, a pile of SYN_SENT is something
    failing to connect — and then the app drew the bar and said nothing. A
    level alone is not news (a busy server legitimately holds thousands of
    TIME_WAIT), so a report needs both a threshold and a climb."""

    WINDOW = 10
    MIN_SAMPLES = 4
    REPEAT_SECONDS = 300.0
    THRESHOLDS = {"CLOSE_WAIT": 32, "SYN_SENT": 16}
    EXPLANATIONS = {
        "CLOSE_WAIT": "a process is not closing its sockets",
        "SYN_SENT": "connections are not completing — unreachable host, "
                    "blocked port or packet loss",
    }

    def __init__(self):
        self._series: Dict[str, collections.deque] = {}
        self._reported: Dict[str, float] = {}

    def feed(self, counts: Dict[str, int], now: Optional[float] = None) -> List[str]:
        """Record one histogram; return the lines worth logging."""
        now = time.time() if now is None else now
        messages: List[str] = []
        for state, threshold in self.THRESHOLDS.items():
            n = int((counts or {}).get(state, 0) or 0)
            series = self._series.setdefault(state, collections.deque(maxlen=self.WINDOW))
            series.append(n)
            if len(series) < self.MIN_SAMPLES or n < threshold:
                continue
            if n <= series[0]:
                continue  # at or below where this window started: not climbing
            last = self._reported.get(state)
            if last is not None and now - last < self.REPEAT_SECONDS:
                continue
            self._reported[state] = now
            messages.append(
                f"{n} sockets in {state} and climbing (from {series[0]}) — "
                f"{self.EXPLANATIONS[state]}")
        return messages
