"""Detectors — one module per signal. Each takes plain dicts and returns
labels or measurements; none reads the OS or touches the history database.

    beacon      endpoints contacted on a metronome
    integrity   where a process runs from (memfd, deleted, /tmp)
    baseline    each program's usual networks, countries, binaries, domains
    parentage   shells under services, new parents
    uploads     hourly upload spikes, large uploads to new places
    health      CLOSE_WAIT / SYN_SENT piles that keep climbing
    dns         tunnel-like names and NXDOMAIN bursts from resolver traffic

The names below are the package's public API.
"""
from blackice.core.detect.baseline import ProcessBaseline
from blackice.core.detect.beacon import BeaconDetector
from blackice.core.detect.health import SocketHealthMonitor
from blackice.core.detect.integrity import (EXE_FLAG_DELETED, EXE_FLAG_MEMFD, executable_flags,
                                            normalize_executable, read_exe_link)
from blackice.core.detect.parentage import (LINEAGE_DEPTH, LINEAGE_SEP, NEW_PARENT, SERVICE_DAEMONS,
                                            SHELL_UNDER, SHELLS, ParentageBaseline, lineage_names,
                                            shell_under_service)
from blackice.core.detect.uploads import (HOUR, NEW_DESTINATION_FLOOR, UPLOAD_TO_NEW, UploadMonitor,
                                          hour_of, percentile, upload_label,
                                          upload_to_new_destination)
from blackice.core.detect.dns import (DNS_NXDOMAIN, DNS_TUNNEL, RCODE_NXDOMAIN, DnsSignals,
                                      base_domain, entropy, tunnel_like)
