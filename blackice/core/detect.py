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


# ---------------------------------------------------------------- parentage

#: Programs that answer the network and have no business starting a shell.
#: A shell somewhere under one of these is the classic shape of a web shell or
#: an exploited database. Interpreters (python, node, java) are deliberately
#: absent: they run applications that start shells for ordinary reasons.
SERVICE_DAEMONS = (
    "nginx", "apache2", "httpd", "lighttpd", "caddy", "php-fpm", "haproxy", "squid",
    "postgres", "postmaster", "mysqld", "mariadbd", "redis-server", "memcached",
    "mongod", "named", "dnsmasq", "unbound", "vsftpd", "proftpd", "pure-ftpd",
    "exim4", "exim", "smbd", "nmbd", "cupsd", "tomcat", "uwsgi",
)
SHELLS = ("sh", "bash", "dash", "zsh", "ash", "ksh", "mksh", "fish", "csh", "tcsh", "busybox")

LINEAGE_SEP = ">"
#: how many ancestors a contact carries in its lineage (nearest last)
LINEAGE_DEPTH = 6

SHELL_UNDER = "SHELL UNDER"
NEW_PARENT = "NEW PARENT"


def _is(name: str, family) -> bool:
    name = str(name or "").lower()
    return any(name == f or name.startswith(f + "-") or name.startswith(f + ":")
               or (f == "php-fpm" and name.startswith("php-fpm")) for f in family)


def lineage_names(lineage) -> List[str]:
    """"systemd>nginx>sh>curl" -> ["systemd", "nginx", "sh", "curl"]."""
    if isinstance(lineage, (list, tuple)):
        return [str(n) for n in lineage]
    return [n for n in str(lineage or "").split(LINEAGE_SEP) if n]


def shell_under_service(lineage) -> List[str]:
    """["SHELL UNDER nginx"] when a shell sits between a network service and
    the program that owns this socket (or owns it itself). Learned nothing,
    needs no history: this shape is suspicious on any machine."""
    names = lineage_names(lineage)
    for i, name in enumerate(names):
        if not _is(name, SERVICE_DAEMONS):
            continue
        if any(_is(below, SHELLS) for below in names[i + 1:]):
            return [f"{SHELL_UNDER} {name}"]
    return []


class ParentageBaseline:
    """Which programs normally start each program that talks to the network.

    `curl` started by cron every night is a habit; `curl` started by a web
    server for the first time is news. Built from the history database, like
    ProcessBaseline, and silent until a program has been seen starting at
    least MIN_OBSERVATIONS times."""

    MIN_OBSERVATIONS = 10
    MAX_PARENTS = 64

    def __init__(self, profiles: Optional[Dict[str, dict]] = None):
        #: {process: {"parents": set(names), "hits": instances seen}}
        self.profiles: Dict[str, dict] = profiles or {}

    def __len__(self) -> int:
        return len(self.profiles)

    def knows(self, process: str) -> bool:
        profile = self.profiles.get(str(process or ""))
        return bool(profile) and profile.get("hits", 0) >= self.MIN_OBSERVATIONS

    def judge(self, point: dict) -> List[str]:
        process = str(point.get("process", "") or "")
        parent = str(point.get("parent", "") or "")
        if not parent or not self.knows(process):
            return []
        if parent in self.profiles[process]["parents"]:
            return []
        return [f"{NEW_PARENT} {parent}{LINEAGE_SEP}{process}"]


# ---------------------------------------------------------------- uploads

HOUR = 3600.0


def hour_of(ts: float) -> float:
    return math.floor(float(ts) / HOUR) * HOUR


def percentile(values: List[float], q: float) -> float:
    if not values:
        return 0.0
    ordered = sorted(values)
    idx = min(len(ordered) - 1, max(0, int(math.ceil(q * len(ordered))) - 1))
    return float(ordered[idx])


class UploadMonitor:
    """A program sending far more than it usually does in an hour.

    Fed with per-process TCP byte deltas (from `ss`), bucketed by clock hour.
    A program's "usual" is the 95th percentile of its recorded hourly uploads;
    it is reported when the current hour passes FACTOR times that and an
    absolute FLOOR, so a program that normally sends 2 KB does not raise an
    alarm over 20 KB. Programs with fewer than MIN_HOURS of history are not
    judged — there is no "usual" yet."""

    FACTOR = 5.0
    FLOOR = 20_000_000          # bytes in one hour
    MIN_HOURS = 12

    def __init__(self, profiles: Optional[Dict[str, List[float]]] = None):
        #: {process: [hourly tx bytes from earlier hours]}
        self.profiles: Dict[str, List[float]] = profiles or {}
        self._usual: Dict[str, float] = {}
        self._hour = 0.0
        self._current: Dict[str, float] = {}
        self._reported: set = set()

    def usual(self, process: str) -> Optional[float]:
        if process in self._usual:
            return self._usual[process]
        history = [v for v in self.profiles.get(process, []) if v > 0]
        value = percentile(history, 0.95) if len(history) >= self.MIN_HOURS else None
        self._usual[process] = value
        return value

    def feed(self, deltas: Dict[str, Tuple[int, int]], now: Optional[float] = None) -> List[dict]:
        """Add {process: (rx, tx)} deltas; return new findings, each once per
        process per hour: {process, sent, usual, hour, label}."""
        now = time.time() if now is None else float(now)
        hour = hour_of(now)
        if hour != self._hour:
            self._hour, self._current, self._reported = hour, {}, set()
        findings = []
        for process, (_rx, tx) in (deltas or {}).items():
            if not tx:
                continue
            sent = self._current[process] = self._current.get(process, 0.0) + float(tx)
            if process in self._reported:
                continue
            usual = self.usual(process)
            if usual is None or sent < self.FLOOR or sent < self.FACTOR * usual:
                continue
            self._reported.add(process)
            findings.append({"process": process, "sent": sent, "usual": usual, "hour": hour,
                             "label": upload_label(process, sent, usual)})
        return findings


def upload_label(process: str, sent: float, usual: float) -> str:
    from blackice.core.util import human_bytes
    return (f"UPLOAD {human_bytes(sent)}/h FROM {process} "
            f"(usual ≤ {human_bytes(usual)}/h)")


#: one endpoint receiving at least this much counts as a large upload
NEW_DESTINATION_FLOOR = 10_000_000
UPLOAD_TO_NEW = "UPLOAD TO NEW DESTINATION"


def upload_to_new_destination(point: dict) -> List[str]:
    """A large upload to somewhere this machine — or this program — has never
    talked to before. Needs the history baselines (NEW / NEW FOR) to mean
    anything, which is why it reads their verdicts instead of its own."""
    sent = int(point.get("tx_bytes", 0) or 0)
    if sent < NEW_DESTINATION_FLOOR:
        return []
    novel = bool(point.get("new")) or any(
        "NEW FOR" in str(lbl) for lbl in point.get("anomaly") or [])
    if not novel:
        return []
    from blackice.core.util import human_bytes
    return [f"{UPLOAD_TO_NEW} {human_bytes(sent)}"]
