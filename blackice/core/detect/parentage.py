"""Who started the program that is talking: shells under services, new parents."""
from typing import Dict, List, Optional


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
