# BLACK ICE - Traffic Visualizer

Minimal hacker‑style network traffic visualizer for Linux, built with **Python + PyQt6**.

Green‑phosphor UI, scanlines, matrix rain, live bandwidth waveform, and a world map
showing your remote connections — with optional **"my location"** marker and rays.




WARNING: this __not__ a hack tool, just a educational project made just 4fun

### Screenshots

**BLACK ICE** — live bandwidth, socket-state histogram, event log, and the watchlist banner
![Dashboard](resources/traffic.png)

**CONTACTS** — every remote endpoint with owner, RX/TX bytes and flags: `⚑` watchlist hits in red, `✓` covered by an allow rule
![Contacts](resources/contacts.png)

**FINDINGS** — everything the detectors raised, deduplicated and counted, open until you acknowledge or snooze it
![Findings](resources/findings.png)

**PROCS** — who started the program that is talking, down to each socket and listener
![Process tree](resources/procs.png)

**LISTEN** — this host's attack surface, TCP and UDP, with exposure and sensitive ports called out
![Listening sockets](resources/listen.png)

**MAP** — offline world outline, contacts clustered by network, with history replay
![Map](resources/map.png)

**STATS** — bandwidth history, top countries and top talkers by real TCP bytes
![Stats](resources/stats.png)

<sub>Screenshots are of a real session on live data, anonymised before display: remote and
LAN addresses are remapped to the documentation ranges (203.0.113.0/24, 192.168.0.0/24),
host names, user names, home paths and command lines are replaced. The only staged part
is the watchlist, which holds a few demo rules. Locations are the GeoIP result for the
real peer.</sub>

---
## Features

Current release: **0.22.0** — one detection engine shared by the window and the headless
modes (`--watch --history` now learns and records like the GUI), DNS signals (tunnel-like
names, NXDOMAIN bursts, a per-program domain baseline; history schema v6), and a package
layout split into `util`, `core/sensors` and `core/detect`. 0.21.0 added a compact layout
for small screens such as the uConsole (1280x720); 0.20.0 added the FINDINGS tab and
hermetic release builds: `make all` produces the Linux executable, the `.deb` and a
Windows installer from pinned docker images.

- Old‑school **BLACK ICE / cyberpunk** interface  :) 
- Live RX/TX bandwidth (per interface or total)  
- **Socket state histogram** — ESTABLISHED / SYN_SENT / TIME_WAIT / CLOSE_WAIT at a glance
- Event console (connections discovered in real time)  
- **Monitoring health** on every tab — last successful socket scan, live/stale/error
  state, and process attribution among observed remote sockets. Updates while the
  view is frozen; hover for scan errors and permission limitations. Scans become
  stale after the greater of 10 seconds or twice the scan interval plus 4 seconds.
- **CONTACTS tab** — sortable/filterable table of remote endpoints, with connection
  state, reverse‑DNS hostname, **RX/TX bytes actually moved**, watchlist flags, a
  right‑click menu and CSV/JSON export
- **LISTEN tab** — what this host is *accepting* on, TCP **and UDP**: bind address,
  owning process and an exposure class (WORLD / LAN / LOCAL), with sensitive
  world‑reachable ports called out, a *world-reachable only* filter and CSV export.
  This is the set `ss -ltun` reports — UDP sockets have no LISTEN state, but a bound
  UDP port still receives from whatever its bind address lets in
- **World map**, offline by default — a bundled 10 KB coastline outline drawn natively
  (wheel to zoom, drag to pan, double‑click to reset); Leaflet/OpenStreetMap still
  available as an ONLINE mode
- Optional **My Location** marker and **rays** from you to remote contacts
- **⌖ MY LOCATION** button — geolocates you in the background and flies the map to your position
- **STATS tab** — bandwidth history plus top countries, top networks (ASN) and
  **top talkers in real bytes**: `ss -tinp` exposes the kernel's own per-socket
  `bytes_sent`/`bytes_received` next to the owning pid, so the ranking is actual
  TCP traffic rather than a count of endpoints. Falls back to endpoint counts
  where `ss` is unavailable, and the panel title always says which it is showing
- **Port-change alerts** — a socket that was not listening a moment ago is called
  out in the event log, and a newly world-reachable sensitive port raises the banner.
  Sockets on ephemeral ports (the kernel's own `ip_local_port_range`) are listed but
  not announced: an outbound-heavy client churns several a minute, and an alert
  channel that cries wolf is one nobody reads
- **HISTORY tab** — browse, filter and export what the history database has recorded
  across earlier runs, including how long this machine has been watched and over how
  many sessions (only when recording is on)
- **History timeline** — HISTORY → **TIMELINE** draws every recorded socket lifetime as a
  bar in a per-program swimlane (or per binary, or per network) over the last 1h–30d, with
  the bandwidth curve on top. Wheel zooms time, drag pans, click a bar for its endpoint,
  owner and duration. A socket whose close was never observed is drawn hollow. Watchlist
  hits are red, binary-integrity flags amber, and the filter box narrows the lanes
- **Map replay** — MAP → **⟲ REPLAY HISTORY** plays recorded connections back on the
  offline map: scrub the slider or press ▶ to watch the last 1h–30d in 20s/60s/3m, with
  closed connections fading out; **WHOLE WINDOW** shows every endpoint in the period at
  once, sized by how many connections it had. Live scanning carries on underneath and the
  live view comes back when replay is switched off
- **PROCS tab** — a process tree: every program that owns a socket, under the chain of
  processes that started it (user, binary, command line, start time), with its connections
  and listeners as leaves. Answers *who launched the thing that is talking* — a shell under
  a web server, a `curl` under a cron job. Filter, *flagged only*, and expand/collapse
  state that survives the once-per-scan refresh; double-click filters CONTACTS to it
- **Per-process behavioural baseline** — with history on, the app learns which networks,
  countries and **binaries** each program normally uses, and flags a contact that falls
  outside its own habits. Habits are recorded per program, so two programs sharing a CDN
  no longer overwrite each other, and a familiar name (`sshd`) running from a binary it
  has never run from is called out. Your machine's record, checkable offline; no feed to
  go stale
- **Executable integrity flags** — a connection whose owning process runs from an
  anonymous memory file (`memfd`, fileless execution), from a binary that has since been
  deleted from disk, or out of `/tmp`, `/var/tmp` or `/dev/shm` is flagged and announced
  once. A binary merely *replaced* by a package upgrade is not, and a real AppImage
  mount under `/tmp/.mount_*` is exempt
- **Beacon detection** — endpoints contacted on a metronome are reported with their
  measured period and jitter
- **Connections between scans** — `ss -E` streams the kernel's own socket-teardown events,
  unprivileged, so a connection that opens and closes inside one scan interval still
  becomes a contact (state `CLOSED`) and a beacon sighting stamped with the moment it
  closed. That includes refused and timed-out attempts — a beacon to a dead server
- **Unusual parentage** — every contact carries the chain of processes that started its
  owner (CONTACTS tooltip, PROCS tab, `lineage` in exports). A shell anywhere under a
  network service (`nginx → sh → curl`, `postgres → sh`) is flagged `⚠SHELL UNDER nginx`
  on sight, history or not. With history on, the app also learns who normally starts
  each program and flags `⚠NEW PARENT nginx>curl` once a program has been seen starting
  10 times
- **Upload signals** — with history on, each program's TCP upload is recorded per clock
  hour; one sending 5× its usual hour (and over 20 MB) is reported in the event log. A
  single endpoint that has received over 10 MB and is NEW, or new for its program, is
  flagged `⚠UPLOAD TO NEW DESTINATION` as the bytes arrive
- **Domain names that were looked up** — run as root, the app follows systemd-resolved's
  query monitor and shows the name the program asked for (`updates.example.com`) in the
  Host column instead of the CDN's PTR record, which moves to the tooltip. `host` rules
  match either name. Unprivileged, resolved refuses the monitor and the app says so
- **DNS signals** — with resolver names available (root), every query is also checked
  for two shapes that need no history: **tunnel-like names** (20+ distinct long,
  random-looking subdomains under one domain in 10 minutes — data encoded into DNS) and
  **NXDOMAIN bursts** (lookups failing for 25+ *different* domains in 5 minutes — a domain
  generation algorithm hunting for its server). With history on, each program also learns
  which domains it looks up and a new one is flagged `⚠DOMAIN x NEW FOR <proc>`. See
  [DNS signals](#dns-signals)
- **Connection lifecycles** — tracks individual local/remote socket pairs through
  first observation, continued activity, and disappearance. Newly observed lifetimes
  feed beacon detection; persistent sockets and the startup snapshot do not.
- **Process identity history** — with recording enabled, select **CONNECTION LIFECYCLES**
  in HISTORY to inspect and export separate lifetimes, PID, executable path, process
  start time, and local endpoint. Shared remote endpoints retain separate owners;
  known process start times distinguish reused PIDs. Existing endpoint history is
  preserved when upgrading. Unavailable process metadata is shown explicitly.
- **Forward-confirmed reverse DNS** — a PTR name that does not resolve back to the
  address it came from is flagged
- **Socket-health alerts** — a climbing pile of `CLOSE_WAIT` (a process leaking sockets)
  or `SYN_SENT` (connections not completing) says so instead of just drawing a bar
- **ASN clustering on the map** — zoomed out, contacts roll up into one marker per
  owning network; zoom past 3× to split them back into individual endpoints
- **Local blocklists** — `include firehol_level1.netset` in the watchlist pulls in a local
  file of IPs/CIDRs, indexed so even a 100k-line list costs a handful of lookups per contact.
  You download and refresh it; the app never does
- **Watchlist rules** — your own CIDR / port / ASN / country / process / host rules
  flag matching contacts red and raise an alert banner
- **FINDINGS tab** — every watchlist hit, exposure, binary-integrity flag, suspicious
  parentage, behavioural observation, beacon, upload and socket-health warning becomes
  one finding: deduplicated, counted, with first and last seen, and **open** until you
  acknowledge it, snooze it for a day, or allow it. The tab badge and the tray pip count
  open findings, so reviewing them puts the pip out. Kept across restarts while HISTORY is on
- **Allow rules** — prefix any rule with `allow` (or right-click a contact → *Allow — stop
  flagging*) to mark what it matches as known and fine: no watchlist hit, no behavioural
  observation, no beacon report, no `--watch` exit code. Binary integrity flags and
  *NEW BINARY* observations are never suppressed
- **▤ HISTORY** toggle — optional, off by default: records contacts and bandwidth to a
  local SQLite database so they survive a restart, and marks endpoints never seen
  before as **NEW**
- **HIDE VIRTUAL NICS** — keep docker/veth/bridge/tunnel interfaces out of the totals
- **FX** intensity — OFF / SUBTLE / FULL for the matrix rain and scanlines
- **Snapshot button** on every tab — save the current view as PNG
- **▭ TRAY** — keep watching when the window is closed; the icon grows a red pip
  while anything is flagged. A sentinel that stops when you close it is not a sentinel
- **⏸ FREEZE** — hold the tables, graphs and map still so you can actually read them.
  Scanning, recording, the detectors, findings and the event log carry on underneath
- **SCAN interval** — 1s to 30s. Every scan walks `/proc`, so a longer interval is
  cheaper on a busy host or a battery
- **Click any STATS rollup** to filter the contact table to that process, network or
  country
- **Right-click a contact → Copy firewall rule** — `nftables`, `iptables` or `ufw`, with
  the address family and flag order already right. Copied as text; nothing is applied
- **▣ SAVE CONFIG** toggle — optional, off by default: remembers window geometry, open tab and layout between runs
- **Headless mode** — `--headless` scans and exports without a GUI, running the same
  detectors as the window; `--history` records and judges against the history database,
  findings included; `--selftest` checks itself
- Offline GeoIP support (MaxMind GeoLite2)  
- No packet sniffing by default (psutil‑based, safe mode)
---

## Requirements

- Linux (Windows: runs, with the Linux-only parts switched off — see below)
- Python 3.9+
- PyQt6
- psutil

Optional:
- `PyQt6-WebEngine` — only for the MAP tab's **ONLINE** (Leaflet) mode; the default
  offline map is drawn natively and works without it
- `geoip2` + `GeoLite2-City.mmdb` for offline geolocation
- `GeoLite2-ASN.mmdb` for the ASN/Org column and the TOP NETWORKS rollup

On Windows the scanner, contacts, listeners, map, history and findings work; what reads
Linux-only interfaces is unavailable and says so: per-process byte counts (`ss`), close
events (`ss -E`), domain names and the DNS signals built on them (systemd-resolved) and
binary integrity flags (`/proc/<pid>/exe`).

---

## Install

```bash
python3 -m venv .venv
source .venv/bin/activate

pip install PyQt6 psutil
# optional: the ONLINE (Leaflet) map mode
pip install PyQt6-WebEngine
# optional offline GeoIP
pip install geoip2
```

---

## Run

```bash
python3 blackice_traffic.py
```

With offline GeoIP:

```bash
GEOIP_DB=/path/to/GeoLite2-City.mmdb python3 blackice_traffic.py
```

An ASN database is picked up the same way (`ASN_DB=/path/to/GeoLite2-ASN.mmdb`);
without it the ASN/Org column and the TOP NETWORKS rollup stay empty.

## Command line

```bash
python3 blackice_traffic.py --selftest
python3 blackice_traffic.py --headless --duration 60 --export contacts.csv

# one JSON object per scan, for jq or a log shipper
python3 blackice_traffic.py --json --duration 3600 | jq -c 'select(.listeners_opened != [])'

# run until stopped; exit 3 on a watchlist hit, 4 on a port newly open to the world
python3 blackice_traffic.py --watch --notify --duration 0
```

Headless scans exit `2` if socket enumeration fails or a watchlist cannot be
parsed/read (including a missing explicit `--watchlist` file). No success record
or export is written for a failed scan. An absent default watchlist is allowed.
The GUI retains its last valid socket snapshot on scan failure and logs the error.

### Detectors in headless runs

Headless runs and the window share one detection engine (`blackice/core/engine.py`), so
a contact is judged identically whoever is watching. Without history that is the
watchlist, exposure, binary integrity, parentage shapes, beacons, socket health and DNS
signals; with `--history` it adds NEW addresses, per-program habits (*NEW FOR*, *NEW
BINARY*, *DOMAIN … NEW FOR*), new parents and upload signals,
and records contacts, lifetimes and bytes to the same database the window reads.
Findings are kept there with their review state, so a finding acknowledged in the
FINDINGS tab stays acknowledged for the next headless run, and one raised at 03:00 by a
`--watch` service is waiting in the tab in the morning.

```bash
# a sentinel that learns: run until stopped, record, report
sudo blackice_traffic --watch --history --notify --duration 0
```

`--watch` prints each detector finding once per run as a `[~]` line (`BEACON`,
`BEHAVIOUR`, `BINARY`, `PARENTAGE`, `UPLOAD`, `HEALTH`, `DNS`); `--json` records carry the
findings first raised in that pass under `findings`, and each contact carries its
verdicts (`new`, `watch`, `allow`, `anomaly`, `beacon`). The summary counts open findings.
History run as root lives in root's home (`/root/.local/share/blackice/history.db`); point
`--history-db` at your own database to share it with the window.

`--watch` exit codes: `0` nothing flagged, `2` error, `3` watchlist hit, `4` a sensitive
port became reachable from any interface. Executable integrity findings (`[~] INTEGRITY`)
and shells under network services (`[~] PARENTAGE`) are printed, and sent with `--notify`,
once per process, but do not change the exit code. An exposure outranks a watchlist hit — a port
that just opened to the world is news about this machine, not about a list.

| flag | meaning |
| --- | --- |
| `--headless` | scan without a GUI, print a summary, optionally export |
| `--duration N` | how long `--headless` keeps scanning (default 10s) |
| `--interval N` | seconds between scans (default 3) |
| `--export PATH` | write contacts to PATH — `.json` for JSON, anything else CSV |
| `--json` | stream one NDJSON record per scan to stdout (implies `--headless`) |
| `--watch` | implies `--headless`; exit 3 on a watchlist hit, 4 on a newly world-reachable sensitive port. With no positive `--duration`, runs until interrupted |
| `--notify` | desktop notification (`notify-send`) for anything `--watch` flags, and for detector findings at warning level (integrity, *NEW BINARY*, *SHELL UNDER*, tunnel-like DNS) |
| `--resolve` | reverse‑DNS every contact (slower) |
| `--watchlist PATH` | use a different rules file |
| `--history` | record to the history database and judge against it, as the window's ▤ HISTORY does (headless modes only) |
| `--history-db PATH` | use a different history database; implies `--history` |
| `--selftest` | run internal checks and exit non‑zero on failure |
| `--version` | print the version and exit |

## Flags column

| flag | meaning |
| --- | --- |
| `NEW` | address never seen in an earlier session |
| `⚑LABEL` | matched one of your watchlist rules |
| `⚠AS… NEW FOR <proc>` | outside this program's learned habits |
| `⚠DOMAIN <domain> NEW FOR <proc>` | a domain this program never looked up before (needs history and resolver names) |
| `⚠<path> NEW BINARY FOR <proc>` | a known program name running from a binary it never used before |
| `✗EXE IN MEMORY (memfd)` / `✗EXE DELETED` / `✗EXE IN /tmp` | where the owning process runs from is suspicious |
| `⚠SHELL UNDER nginx` | a shell sits between a network service and this socket's owner |
| `⚠NEW PARENT cron>curl` | this program was started by something that never started it before |
| `⚠UPLOAD TO NEW DESTINATION 12 MB` | a large upload to an address or network never used before |
| `◷BEACON ~300s ±2s ×14` | contacted on a regular timer |
| `?PTR` | the hostname does not resolve back to this address |
| `✓LABEL` | covered by an allow rule — watchlist, behavioural and beacon flags suppressed |

## Watchlist

Rules live in a plain, hand‑editable file next to the config:

```
~/.config/blackice/watchlist.txt
```

One rule per line, `#` starts a comment:

```
cidr      185.220.100.0/22   TOR EXIT RANGE
port      3389               RDP
asn       AS13335            CLOUDFLARE
country   RU
process   nc
host      .example.com
include   firehol_level1.netset   FIREHOL L1

allow cidr     10.20.0.0/16       OFFICE VPN
allow process  syncthing
```

`include` pulls in a **local blocklist file**: one IP or CIDR per line, `#` or `;`
comments, anything after the first token ignored — the shape FireHOL netsets,
Spamhaus DROP and plain IP dumps already have. Relative paths are taken from the
watchlist's folder. Lists are indexed by prefix length, so a 100,000-line file costs a
couple of dozen set lookups per contact, not 100,000 comparisons. Lines that are not
addresses are counted and skipped (the editor's tooltip and the event log say how many);
a missing or unreadable file is an error, exactly like a malformed rule. Fetching and
refreshing the file is up to you — the app never downloads it, which keeps the "no feed
to go stale" promise honest: the list is as fresh as you made it, and you can see its date.

Matching contacts turn red, get the rule's label in the **Flags** column, and raise the
alert banner on the BLACK ICE tab. Nothing here is downloaded or updated: a bundled
"known bad" list would be stale the day it shipped and unverifiable offline, so the
rules are yours alone. Press **✎ EDIT RULES** to edit the file in-app — it parses on
every keystroke and names the line number of anything malformed before you save —
**⚑ RULES** to reload it after editing it elsewhere (the reload is retroactive), or
right‑click a contact to append a rule for it.

### Allow rules

Any rule kind can be turned around by starting the line with `allow`. Whatever an allow
rule matches is treated as known and fine: watchlist hits are dropped, the behavioural
baseline's *new network / country / domain* observations, beacon reports and upload
signals are silenced, and `--watch` does not exit 3 for it. `allow host example.net`
also silences DNS signals (tunnel-like names) under that domain. The row shows `✓LABEL` so it is always visible
*why* nothing is flagged, `--json` records list it under `allowed`, and exports carry
the `✓` label in their flags column. The beacon detector keeps measuring underneath,
so deleting the allow rule brings its report straight back.

Allow rules are checked per contact, against any watch rule: `allow process syncthing`
silences a `country` or `include` hit for syncthing's traffic and nobody else's. Two
things are never suppressed, because the rule an impersonator would most like you to
write is `allow process sshd`: binary integrity flags (`✗EXE …`) and *NEW BINARY*
observations. Right-click a contact → **Allow — stop flagging** to append an allow rule
for its address, its network or its program.

An allow rule can only match what the scan can see. `allow process X` does not cover a
socket whose owner is unknown — one already in `TIME_WAIT`, or another user's socket
when the app is not root — so a few of that program's connections can stay flagged.
For CDN or service traffic, `allow cidr` or `allow asn` is the sturdier choice.

## Findings

The event log scrolls and the banner starts from zero on every launch, so something
raised at 03:00 or while the window was minimised was easy to miss. The **FINDINGS** tab
keeps it: one row per *thing* — this rule hit by this endpoint, this program running out
of `/tmp`, a shell under this server — not per sighting. Repeats raise the count and move
*Last Seen*; the wording follows the latest measurement (a beacon's period, an upload's
size) without splitting into new rows.

| severity | kinds |
| --- | --- |
| `ALERT` | watchlist hits, a sensitive port newly reachable from any interface |
| `WARN` | binary integrity (`memfd`, deleted, `/tmp`), *NEW BINARY*, *SHELL UNDER*, tunnel-like DNS names |
| `INFO` | new network / country / domain / parent for a program, beacons, uploads, socket health, NXDOMAIN bursts |

Each finding is **open** until reviewed:

- **✓ ACKNOWLEDGE** — looked at. It keeps counting if it happens again but stays reviewed,
  so a chatty watchlist hit does not keep nagging.
- **◷ SNOOZE 24H** — out of the way for a day. If it happened again meanwhile it comes back
  open; if it stayed quiet it settles as acknowledged.
- **↺ REOPEN**, **✓ ACK ALL SHOWN** (respects the filter), and right-click → *Allow — stop
  flagging*, which appends an allow rule and acknowledges the finding. Allow is offered only
  where an allow rule would apply — never for integrity, NEW BINARY or SHELL UNDER.

Open findings are listed first, most severe first; **SHOW REVIEWED** brings back the rest.
Double-click a row to filter CONTACTS to its address, and **⤓ EXPORT CSV** writes every
finding with its full detail. The tab badge (`FINDINGS · 3`) and the tray pip count open
alerts and warnings; acknowledging them puts the pip out, which it previously never did.

Findings exist for the session without HISTORY. With HISTORY on they are written to the
history database (table `findings`) along with their review state, earlier
sessions' findings are merged back in, they age out with the 30-day retention, and
**⌫ FORGET ALL** deletes them too. Every scan is judged, frozen view or not: FREEZE holds
the table and map still, while findings keep arriving and the badge keeps counting.

## DNS signals

Resolver traffic says things the socket table cannot: what was *asked*, including what
never led to a connection. With systemd-resolved's monitor available (root), every query
goes through three checks:

| finding | shape | needs |
| --- | --- | --- |
| `DNS TUNNEL-LIKE n high-entropy names under example.net in 10m` | 20+ distinct subdomains under one registrable domain within 10 minutes, each with a label near the 63-byte limit or 24+ characters of high-entropy (base32/base64/hex-like) text | nothing |
| `DNS NXDOMAIN BURST n unknown domains in 5m` | lookups failing with NXDOMAIN for 25+ *different* registrable domains within 5 minutes | nothing |
| `DOMAIN example.net NEW FOR curl` | a program looking up a domain it never used, once it has 20+ recorded lookups | HISTORY |

They are measurements, like a beacon's period. CDNs and telemetry mint opaque hostnames,
so one odd name never counts — only a pile of distinct ones under the same domain does.
A typo or a search domain appended to a short name fails under one domain and is not a
burst. Single-label names and `.local`, `.lan`, `.home.arpa`, `.internal` and reverse
(`.arpa`) lookups are skipped; long all-digit names (DNSBL lookups) are not "random".

The resolver does not say which program asked, so tunnel and NXDOMAIN findings are about
the machine, not a process; `allow host example.net` silences a domain you know, and the
FINDINGS tab offers it on right-click. The per-program domain baseline is recorded in
schema v6 (`process_domains`) from the names contacts were looked up as, and like every
habit it ages out with the 30-day retention and is emptied by **⌫ FORGET ALL**.

## History

**▤ HISTORY** is off by default and nothing is written until you turn it on. With it on,
contacts and a once‑a‑minute bandwidth sample are recorded to (headless `--history` runs
record the same contacts, lifetimes, bytes and findings, but no bandwidth samples):

```
~/.local/share/blackice/history.db
```

The addresses already in that database form a baseline, so an endpoint this machine has
never contacted before is flagged **NEW** for the session — private, loopback and
link-local addresses are never flagged, so your own LAN does not drown the signal.
Rows older than 30 days are dropped on startup. Turning the toggle off closes the
database and stops recording. The **HISTORY** tab shows what is in there — sortable,
filterable, exportable to CSV, with a **⌫ FORGET ALL** button that empties it.

Writes happen on a background thread (the UI never waits for a disk sync), and an open
socket's lifetime record is refreshed at most once a minute — opens and closes are still
written as they are seen. Bytes moved per endpoint (TCP, from `ss`) are recorded too, so
the HISTORY table has RX/TX. The schema is versioned with SQLite's `PRAGMA user_version`;
an older database is upgraded one numbered step at a time, each step atomic, and a
database written by a *newer* release is refused rather than modified.

Building on a fresh machine
-------------

Two system packages and one command:

```bash
sudo apt-get install build-essential dpkg-dev python3-venv python3-pip
make deb
```

The build creates `./.venv` from `requirements.txt` on first run (PyInstaller
lives there, not on the system Python) and drops the `.deb` in `build/`.
`make bin` stops after the standalone binary. `make distclean` removes the
venv along with the build output.

The MaxMind `GeoLite2-City.mmdb` / `GeoLite2-ASN.mmdb` databases are not
redistributable and are not in the repository. If you drop them in the project
root before building they get bundled into the package; without them the build
succeeds and the geolocation columns stay empty.

To build against an interpreter you manage yourself, point `PYTHON=` at it —
the build then never touches `.venv` and fails if PyInstaller is missing there.
`NO_BOOTSTRAP=1` disables the automatic venv creation entirely.

Building deb package
------------- 

Nothing beyond the packages above (`dpkg-deb` ships with `dpkg`):
```
make deb        # or: ./build_linux_bin.sh && ./build_deb.sh
```
`make deb-arm64` is the same on an arm64 host. The package installs the binary to
`/usr/bin/blackice_traffic`, its resources to `/usr/lib/blackice_traffic/` and a menu entry
to `/usr/share/applications/`.

Building linux binary (PyInstaller) 
------------- 
Run build:
```
./build_linux_bin.sh       # or: make bin
```
The script writes `blackice_traffic.spec` from its PyInstaller flags and builds from it,
leaving the system's graphics stack out of the bundle — X11/xcb, OpenGL/GBM/DRM,
fontconfig/freetype and the C++ runtime. The GPU driver always comes from the system and
fails to start next to older bundled copies, so the binary uses the system's; every desktop
has them. The result is `dist/blackice_traffic`, and `make bin` also copies it to the
project root.

Building Windows binary (PyInstaller) 
------------- 
On a Windows machine with Python and the requirements installed:
```
./build_win.cmd
```
Or from Linux, with no Windows machine at all: `make windows` (below).

Release builds (hermetic, docker)
-------------

```bash
make all        # everything below
make linux      # Linux executable + .deb
make windows    # Windows x64 installer + portable zip
```

The only host requirement is docker. Artefacts land in `release/` with a `SHA256SUMS`:

| file | what |
| --- | --- |
| `blackice_traffic-<ver>-linux-<arch>` | single-file Linux executable, runs on glibc ≥ 2.31 (Ubuntu 20.04+, Debian 11+, Fedora 32+) |
| `blackice-traffic_<ver>_<arch>.deb` | the same, packaged |
| `BlackIce-Traffic-Setup-<ver>-x64.exe` | Windows installer (NSIS): Program Files, Start menu, optional desktop shortcut, uninstaller in *Apps & features* |
| `blackice_traffic-<ver>-windows-x64-portable.zip` | the same build without installing |

What makes them hermetic:

- **Pinned toolchain.** Each build runs in an image built from a base pinned by digest
  (`packaging/images.env`), with Debian packages from `snapshot.debian.org` frozen at a fixed
  date and every Python package — transitive ones included — pinned to one wheel by sha256
  (`packaging/lock/linux.txt`, `packaging/lock/windows.txt`, installed with `--require-hashes`).
  The image tag is a hash of all of that, so a changed toolchain is never mistaken for the old one.
- **No network during the build.** The build step runs with `--network none` on a read-only
  mount of the source, copied into the container minus `.git`, `.venv`, `build/`, `dist/` and
  editor state. Nothing from the host's Python, venv or `PATH` is involved.
- **Built for old systems.** The Linux build uses Debian 11 (glibc 2.31) so the executable runs on
  older distributions than the build host. The Windows build runs the official Windows CPython
  under Wine; PyInstaller makes a one-folder build (no unpacking to `%TEMP%` on every start, no
  UPX), and NSIS — native on Linux — wraps it.
- **Host graphics stack.** The Linux executable bundles Python, Qt and their libraries but
  uses the system's X11/xcb, OpenGL/GBM/DRM, fontconfig/freetype and C++ runtime
  (`libstdc++`, `libgcc_s`, `libexpat`, `libz`). The GPU driver always comes from the host,
  and it fails to start next to older bundled copies (*Could not initialize GLX*). Every
  desktop has these; the `.deb` depends on them.
- **Smoke-tested.** Every build runs the built artefact with `--version` and `--selftest`
  before copying it out (the Windows one under Wine), and fails if it crashes.

The first run builds the two toolchain images (a few minutes; the Wine image is ~4 GB) and
later runs reuse them. To move to new dependency versions, edit `requirements.txt` and run
`make lock` (needs network), then commit the updated lock files; to move the base images or
the Debian snapshot, edit `packaging/images.env`.

Limits worth knowing: what is built is the working tree as it is, uncommitted changes
included, so build releases from a clean checkout. The MaxMind databases are bundled when
present in the project root, as with `make deb`, and their licence restricts redistribution.
The Windows build leaves out PyQt6-WebEngine, so the MAP tab offers the offline map only.
The artefacts are not code-signed, so Windows SmartScreen will warn on first run, and they are
not yet byte-for-byte reproducible between runs (PyInstaller embeds build paths and times).

---

## Configuration (optional)

Saving is **off by default** — out of the box the app writes nothing and always
starts from its defaults.

Press **▣ SAVE CONFIG** in the top bar of the BLACK ICE tab to turn it on. From
then on the following is restored on the next launch:

- window geometry and maximized state (re-centered if the saved monitor is gone)
- the selected tab
- the interface picked on the BLACK ICE and STATS tabs, and the STATS time window
- the CONTACTS column widths, sort column/direction and filter text
- the MAP splitter position, map mode, the *Show my location + rays* checkbox and
  the *Cluster by ASN* checkbox
- the FX intensity, the hide-virtual-NICs switch, and the LISTEN tab's filter and
  column widths
- whether history recording was on, whether the tray was on, and the scan interval

The FREEZE state is deliberately *not* restored: starting up already frozen would look
exactly like a tool that is not working.

State lives in a plain, hand-editable INI file:

```
~/.config/blackice/blackice_traffic.ini
```

Turning the toggle off deletes every stored key (the flag itself stays, so the
app knows not to restore). Deleting the file by hand has the same effect.

---

## Map notes

- **OFFLINE** (the default) draws a bundled Natural Earth 1:110m coastline —
  119 rings, 2505 points, 10 KB in `resources/world.bin` — with no network access at
  all. **ONLINE** adds OpenStreetMap tiles, which does reach the internet.
- Leaflet is **vendored** in `resources/leaflet` (BSD-2-Clause, licence included) and
  inlined into the page. It used to be fetched from a CDN on every launch, which is a
  third party able to change code running inside a security tool. Only the map tiles
  still come from the network; if the vendored copy is missing the app falls back to
  the CDN and says so.
- Zoomed out, markers are rolled up by ASN — forty endpoints in one datacentre draw
  as one circle labelled with its count. Zoom past 3× (or untick *Cluster by ASN*)
  for individual endpoints. Contacts with no ASN cluster by a coarse geographic cell
- Private and Docker IPs are labeled as **LOCAL**; loopback contacts are dropped by
  the scanner rather than shown
- Connections without coordinates are not placed on (0,0)
- "My location" is optional and can be toggled in the MAP tab

---

## Tests

```bash
make test        # or: QT_QPA_PLATFORM=offscreen python3 -m unittest discover -s tests
```

### End-to-end tests (hermetic)

```bash
make test-e2e    # needs docker; see tests/e2e/README.md
```

The unit suite learns about the socket table from a mock, which proves the code
handles the records it is given but not that those records look like what the
kernel produces. That gap is where the bugs have actually been: UDP listeners
were missing from the LISTEN tab for a whole release because a mocked `status`
said `LISTEN` and a real one says `NONE`.

The end-to-end suite runs the app inside a container with `--network none`, so
`psutil.net_connections()` returns **exactly the sockets the test opened** rather
than the ~200 a real desktop has. Nothing is mocked: it opens real sockets, moves
a known 200,000 bytes and asserts the `ss`-derived RX/TX figure matches to the
byte, drives `--watch` to each of its exit codes off real port changes, and checks
history and config survive a `SIGKILL`. It runs twice — once as root and once as
`nobody` — because the process-attribution story differs between them.

GeoIP and ASN are tested for real too: `tests/mmdb_writer.py` writes a genuine MaxMind DB
(search tree, data section, metadata) that the real `geoip2`/`maxminddb` readers open —
both the C extension and the pure-Python reader — so a real connection to a parked
"Moscow" address is located, mapped and trips `country`/`asn` rules for `--watch` exit 3.
The suite also checks close events (a connection that lives between two scans) and
parentage (a program named `nginx` starting `sh` starting a client) against real
processes and sockets.

It also benchmarks the scanner: 50, 200 and 800 real TCP connections, CPU per scan
printed per size, with a loose per-socket ceiling and a check that cost grows no faster
than linearly. On a laptop the full scan path costs about 0.04 ms of CPU per socket.

These tests skip outside the container, so neither suite needs the other and
Docker is not required to develop.

## Code layout

```
blackice_traffic.py   launcher (and a compatibility module re-exporting every name)
blackice/
  util/       generic helpers: fmt (sizes, times, CSV-safe text), net (address, port
              and interface classification), runtime (resource paths, subprocesses)
  core/       no Qt
    sensors/  what reads the OS: scanner, close events (ss -E), resolver monitor,
              per-socket bytes (ss), process tree, lifecycles, GeoIP, reverse DNS
    detect/   one module per signal: beacon, integrity, baseline, parentage,
              uploads, health, dns — plain dicts in, labels out
    engine.py the DetectionEngine: rules + baselines + detectors + findings,
              shared by the window and the headless modes
    rules.py, findings.py, store.py (history, schema migrations), listeners.py,
    model.py, aggregate.py, timeline.py, bandwidth.py, rollup.py
  ui/         PyQt6 tabs (incl. FINDINGS), painted widgets, background threads
              (scanner, resolver, store writer); views over the engine's verdicts
  cli/        --headless / --json / --watch / --selftest and main()
tests/    unit suite (unittest, offscreen Qt); e2e/ hermetic docker suite;
          mmdb_writer.py writes synthetic GeoLite2 databases for the GeoIP tests
packaging/  release builds: pinned images (images.env), dependency locks (lock/),
          Dockerfiles, build scripts, the Windows installer script (windows/installer.nsi)
build_linux_bin.sh, build_deb.sh, build_win.cmd   local (non-docker) builds
```

Data flows one way: `sensors` produce records, the engine runs `detect` over them and
keeps findings, `store` persists, and `ui`/`cli` present. `util`, `core` and `cli` never
import PyQt6, so `--headless`, `--watch` and `--selftest` run on a
machine with no display and no Qt installed; the GUI is imported only when it starts.

## What it does not do

The status line on the BLACK ICE tab reports the capabilities actually loaded, and
nothing else. In particular this tool does **not** capture packets — everything it
shows comes from the kernel socket table via psutil, plus `ss` for per-process byte
counters. It does not filter, block or shape traffic. Per-process bytes are TCP
only (`tcp_info` has no UDP equivalent), sockets owned by other users are counted
under *(other users)* unless you are root.

A socket that opens and closes between two scans is caught by `ss -E` close events, with
limits measured rather than assumed: TCP teardowns arrive with their peer address
(completed, refused and timed-out connections alike); UDP teardowns usually arrive with
the address already cleared and are skipped; a refusal decided on this host (a local
address) produces no event. The owning program is gone by the time the event is read, so
it is named only when a scan saw the same local socket earlier — otherwise the contact
is unattributed.

Domain names come from systemd-resolved's monitor socket, which is root-only on stock
systemd; the parser follows the systemd 255 varlink schema and is tested against
fixtures of it, not against a live monitor. Other resolvers (a local dnsmasq, DoH in the
browser) bypass resolved and are not seen — and neither are their queries by the DNS
signals, so a tunnel over DoH or a hard-coded resolver is invisible to them.

Parentage needs the process table: unprivileged, other users' processes have no
visible parents and are not judged. Programs that legitimately run shells under a
server (CGI scripts) will keep reporting `SHELL UNDER`; like NEW BINARY and the
integrity flags it cannot be silenced by an allow rule, because the rules that would
silence it are written for other reasons and a web shell would ride on them. Upload
signals count TCP only, need history, and judge a program after 12 recorded hours.

The firewall rules in the right-click menu are generated as **text on your clipboard**
and nothing more. This tool reports; it does not touch the network, and the gap between
"here is the rule" and "I ran it for you" is the whole disclaimer.

Mapping a socket to the process that owns it means reading `/proc/<pid>/fd`, which
is permitted only for your own processes. Run unprivileged, roughly half the Process
column comes back blank; the status line says what share could not be attributed, so
a blank cell reads as *not permitted to know* rather than *no process*.

The behavioural baseline needs history recording on, and judges only programs it has
at least 20 recorded contacts for. Habits recorded before 0.17.0 are carried over on
upgrade but have no binary path, so the NEW BINARY check starts once a program has been
seen with one. Snap revisions, Nix store hashes and AppImage mount names are ignored when
comparing binaries, so an update is not a new binary. Executable flags need to read
`/proc/<pid>/exe`, which — like process attribution — works only for your own processes
unless you are root. Beacon detection uses newly observed socket lifetimes
and ignores startup sockets, persistent connections, and uncertain opens after failed
scans. Periods below 45 seconds remain excluded to avoid short application bursts.
A reported period is a measurement, not an accusation — an updater can be periodic too.

Lifecycle tracking is sampled, not packet capture: short connections and reconnects
that reuse the same tuple entirely between scans can be missed. “Closed (observed)”
means an identity disappeared from a successful scan, not that a TCP FIN was captured.
History shows the last observation and leaves the end unknown until disappearance is
observed; stopping the app does not invent close events. Permission changes can split
an identity, and unavailable start times limit PID-reuse detection. Process paths are
recorded only while HISTORY is enabled and follow its retention and Forget All controls.
Headless `--json` records include a `connections` array with full lifecycle snapshots
and disappearance events; endpoint CSV/JSON exports remain aggregate contact summaries.

Turning on *Show my location* — including restoring it from a saved config — sends
your public IP to `ifconfig.co` / `ipapi.co`. The app says so in the event log when
it happens. Nothing else here reaches the network unless you switch the map to
ONLINE mode.

## Disclaimer

This tool is **visualization only**.
It does not block traffic, inject packets, or perform intrusion (not yet).
The LISTEN tab reports your own machine's listening sockets; it does not scan anyone.
Use responsibly ;).

---

> BLACK ICE DEFENDER — observe the net.
