"""What each program on this machine normally talks to."""
from typing import Dict, List, Optional

from blackice.core.detect.dns import base_domain
from blackice.core.detect.integrity import normalize_executable
from blackice.util.net import is_privateish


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
    #: lookups recorded for a program before a domain it never used is news;
    #: domains come only from resolver names, so this counts those alone
    MIN_DOMAIN_OBSERVATIONS = 20
    MAX_DOMAINS = 2048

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
        # The name the program looked up, when the resolver told us: sharper
        # than the network, since one CDN network serves thousands of sites.
        domain = base_domain(point.get("domain", ""))
        if (domain and profile.get("domain_hits", 0) >= self.MIN_DOMAIN_OBSERVATIONS
                and domain not in (profile.get("domains") or ())):
            hits.append(f"DOMAIN {domain} NEW FOR {process}")
        return hits
