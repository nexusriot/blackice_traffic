"""The records a socket scan produces."""
from dataclasses import dataclass, field
from typing import List


from blackice.core.util import EXPOSURE_UNKNOWN


@dataclass
class ConnPoint:
    ip: str
    port: int
    proto: str
    lat: float
    lon: float
    label: str
    ts: float
    process: str = ""
    asn: str = ""
    state: str = ""
    country: str = ""
    host: str = ""
    location: str = ""
    pid: int = 0
    executable: str = ""
    process_started: float = 0.0
    local_ip: str = ""
    local_port: int = 0
    connection_id: str = ""
    lifecycle: str = ""
    #: executable_flags() for the owning process: memfd, deleted, scratch dir
    exe_flags: List[str] = field(default_factory=list)


@dataclass
class ListenPoint:
    """A socket this host is accepting on. Unlike a contact this is a state,
    not an event: every scan replaces the whole set."""
    ip: str
    port: int
    proto: str
    process: str = ""
    pid: int = 0
    exposure: str = EXPOSURE_UNKNOWN
    note: str = ""

    @property
    def key(self) -> str:
        return f"{self.proto}:{self.ip}:{self.port}"
