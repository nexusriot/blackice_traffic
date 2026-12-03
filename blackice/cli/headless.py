"""--headless, --json and --watch.

Each scan goes through the same DetectionEngine the window uses; --history
attaches the same history database, so a headless run judges, learns and
records exactly what the GUI would have."""
import json
import os
import shutil
import subprocess
import sys
import time
from typing import Dict, List, Optional, Tuple


from blackice import APP_NAME, APP_VERSION
from blackice.core.detect import shell_under_service
from blackice.core.sensors.dnswatch import DnsMonitor, DomainCache
from blackice.core.sensors.sockevents import SocketEventMonitor
from blackice.core.aggregate import ContactAggregator, write_contacts_csv, write_contacts_json
from blackice.core.engine import DetectionEngine
from blackice.core.findings import ALERT, INFO, WARN
from blackice.core.sensors.rdns import reverse_lookup
from blackice.core.rules import RuleSet, default_watchlist_path
from blackice.core.sensors.scanner import SocketScanner
from blackice.core.store import SessionStore
from blackice.core.listeners import EXPOSURE_WORLD, describe_listener, is_notable_listener, listener_diff, listener_key
from blackice.util.fmt import human_bytes


#: --watch exit codes. 0/2 keep their usual meanings; the rest say what was
#: seen, so a cron job or a systemd unit can branch on it without parsing
#: anything. An exposure change outranks a watchlist hit: a port that just
#: opened to the world is news about this machine, not about a list.
EXIT_OK = 0


EXIT_ERROR = 2


EXIT_WATCHLIST = 3


EXIT_EXPOSURE = 4


def notify(title: str, body: str) -> bool:
    """Best-effort desktop notification. False when there is nobody to tell."""
    binary = shutil.which("notify-send")
    if not binary:
        return False
    try:
        subprocess.run([binary, "-a", APP_NAME, title, body],
                       timeout=5, check=False, capture_output=True)
        return True
    except (OSError, subprocess.SubprocessError):
        return False


def emit_scan_json(pass_no: int, contacts: List[dict], listeners: List[dict],
                   opened: List[dict], closed: List[dict],
                   states: Dict[str, int],
                   proc_bytes: Dict[str, Tuple[int, int]],
                   rules: "RuleSet", stream=None, lifecycles=None,
                   findings=None) -> dict:
    """One newline-delimited JSON object per scan.

    NDJSON rather than one big document at the end: the point of a stream is
    that `jq` or a log shipper sees each pass as it happens, and a run that is
    killed at hour six still leaves five hours of valid records behind."""
    now = time.time()
    record = {
        "ts": now,
        "iso": time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(now)),
        "pass": pass_no,
        "version": APP_VERSION,
        "contacts": contacts,
        "listeners": listeners,
        "listeners_opened": opened,
        "listeners_closed": closed,
        "connections": lifecycles or [],
        "states": states,
        "proc_bytes": {name: {"rx": rx, "tx": tx}
                       for name, (rx, tx) in sorted(proc_bytes.items())},
        "flagged": [
            {"ip": c.get("ip"), "port": c.get("port"), "proto": c.get("proto"),
             "flags": hits}
            for c in contacts for hits in [rules.match(c)] if hits
        ],
        # What an allow rule silenced, so a log reader can tell "nothing
        # matched" from "matched, and the user said it is fine".
        "allowed": [
            {"ip": c.get("ip"), "port": c.get("port"), "proto": c.get("proto"),
             "allow": labels}
            for c in contacts for labels in [rules.allowed(c)] if labels
        ],
        # Findings raised for the first time in this run, every detector
        # included — the same rows the FINDINGS tab would have gained.
        "findings": [
            {k: f.get(k) for k in ("kind", "severity", "subject", "label", "process")}
            for f in findings or ()
        ],
    }
    target = stream if stream is not None else sys.stdout
    target.write(json.dumps(record, default=str) + "\n")
    target.flush()
    return record


def _watch_report(contacts: List[dict], opened: List[dict], rules: "RuleSet",
                  want_notify: bool, out) -> int:
    """Turn one scan into a --watch verdict, announcing anything found."""
    verdict = EXIT_OK
    exposed = [l for l in opened
               if l.get("exposure") == EXPOSURE_WORLD and l.get("note")]
    for listener in exposed:
        line = describe_listener(listener)
        print(f"  [!] EXPOSURE  {line}", file=out)
        if want_notify:
            notify(f"{APP_NAME}: port exposed", line)
        verdict = max(verdict, EXIT_EXPOSURE)
    for contact in contacts:
        hits = rules.match(contact)
        if not hits:
            continue
        line = f"{contact.get('ip')}:{contact.get('port')} — {', '.join(hits)}"
        print(f"  [!] WATCHLIST  {line}", file=out)
        if want_notify:
            notify(f"{APP_NAME}: watchlist hit", line)
        verdict = max(verdict, EXIT_WATCHLIST)
    return verdict


def _integrity_report(contacts: List[dict], seen: set, want_notify: bool, out):
    """Announce each (program, binary flag) once per run. Reported, not an
    exit code: the --watch codes are a contract scripts already branch on,
    and a deleted binary is a reason to look, not a verdict."""
    for contact in contacts:
        for flag in contact.get("exe_flags") or []:
            who = contact.get("executable") or contact.get("process") or "?"
            signature = (contact.get("pid"), who, flag)
            if signature in seen:
                continue
            seen.add(signature)
            line = (f"{flag} — {contact.get('process') or '?'} pid {contact.get('pid') or '?'}"
                    f" ({who}) → {contact.get('ip')}:{contact.get('port')}")
            print(f"  [~] INTEGRITY  {line}", file=out)
            if want_notify:
                notify(f"{APP_NAME}: suspicious binary", line)
        for label in shell_under_service(contact.get("lineage")):
            signature = (contact.get("pid"), contact.get("process_started"), label)
            if signature in seen:
                continue
            seen.add(signature)
            line = (f"{label} — {str(contact.get('lineage')).replace('>', ' → ')}"
                    f" pid {contact.get('pid') or '?'} → {contact.get('ip')}:{contact.get('port')}")
            print(f"  [~] PARENTAGE  {line}", file=out)
            if want_notify:
                notify(f"{APP_NAME}: shell under a network service", line)


#: finding kind -> tag in the --watch log. Watchlist and exposure are the
#: [!] lines above; integrity and SHELL UNDER keep their own report.
_FINDING_TAGS = {"behaviour": "BEHAVIOUR", "binary": "BINARY", "parentage": "PARENTAGE",
                 "beacon": "BEACON", "upload": "UPLOAD", "health": "HEALTH", "dns": "DNS"}


def _findings_report(found: List[dict], want_notify: bool, out):
    """Announce detector findings, each once per run. Like integrity, they
    are reported and never change the exit code: a beacon or a new network
    for a program is a measurement, and the codes are a contract."""
    for f in found:
        tag = _FINDING_TAGS.get(f["kind"])
        if tag is None or str(f["label"]).startswith("SHELL UNDER"):
            continue
        who = f" ({f['process']})" if f.get("process") and f["process"] != f["subject"] else ""
        if f["kind"] in ("upload", "health"):
            line = f"{f['label']}{who}"
        elif f["kind"] == "dns":
            examples = ", ".join((f.get("detail") or {}).get("examples") or [])
            line = f["label"] + (f" (e.g. {examples})" if examples else "")
        else:
            line = f"{f['label']} — {f['subject']}{who}"
        print(f"  [~] {tag:<9} {line}", file=out)
        if want_notify and f.get("severity") in (ALERT, WARN):
            notify(f"{APP_NAME}: {tag.lower()}", line)


def _open_history(args, engine: "DetectionEngine", out) -> bool:
    """--history: record to the database and judge against what it learned."""
    store = SessionStore(getattr(args, "history_db", None) or None)
    if not engine.attach_store(store):
        print(f"[!] history unavailable: {store.error}", file=sys.stderr)
        return False
    contacts, _samples = store.counts()
    print(f"  history   : {store.path} ({contacts} contacts, "
          f"{len(store.baseline)} known hosts, "
          f"{engine.learned_processes()} program(s) with a baseline)", file=out)
    return True


def run_headless(args) -> int:
    """Scan without a GUI, then write what was seen.

    Same scanner and detection engine the window uses, so this can run over
    ssh, in a cron job or as a service and produce exactly the contacts and
    findings the CONTACTS and FINDINGS tabs would have shown."""
    rules = RuleSet.load(args.watchlist or default_watchlist_path(),
                         required=bool(args.watchlist))
    for err in rules.errors:
        print(f"[!] watchlist: {err}", file=sys.stderr)
    if rules.errors:
        return EXIT_ERROR

    scanner = SocketScanner(interval=args.interval)
    # Lineage is what the parentage check reads; cheap next to the scan itself.
    scanner.collect_processes = True
    # Sockets that live between two scans, and the names programs looked up.
    # Both degrade to "unavailable" on their own; neither can fail a run.
    domains = DomainCache()
    dns = DnsMonitor(domains)
    events = SocketEventMonitor()
    monitors = []
    if os.environ.get("BLACKICE_NO_MONITORS") != "1":
        scanner.domains, scanner.events = domains, events
        monitors = [dns, events]
        for monitor in monitors:
            monitor.start()
        time.sleep(0.2)  # let `ss -E` subscribe before the first scan
    agg = ContactAggregator(rules)
    engine = DetectionEngine(rules)
    listeners: List[dict] = []
    states: Dict[str, int] = {}
    previous: Optional[Dict[str, dict]] = None

    # In --json mode stdout carries nothing but NDJSON, so the human summary
    # moves to stderr and the stream stays safe to pipe into jq.
    out = sys.stderr if args.json else sys.stdout
    if (getattr(args, "history", False) or getattr(args, "history_db", None)) \
            and not _open_history(args, engine, out):
        for monitor in monitors:
            monitor.stop()
        return EXIT_ERROR

    # --watch with no positive duration is the systemd/cron shape: run until
    # something stops it.
    forever = bool(args.watch) and args.duration <= 0
    deadline = None if forever else time.time() + max(0.0, args.duration)
    verdict = EXIT_OK
    passes = 0
    integrity_seen: set = set()
    try:
        while True:
            points, listen, st = scanner._scan_psutil()
            if scanner.scan_error:
                print(f"[!] {scanner.scan_error}", file=sys.stderr)
                return EXIT_ERROR
            if args.resolve:
                for p in points:
                    if not p.host:
                        p.host = reverse_lookup(p.ip)
            contacts = [p.__dict__ for p in points]
            listeners = [l.__dict__ for l in listen]
            states = st
            passes += 1

            current = {listener_key(l): l for l in listeners}
            opened, closed = listener_diff(previous, current)
            previous = current
            # Bytes first: an upload to a new destination is judged from them.
            proc_bytes = scanner.proc_io.sample()
            engine.update_bytes(scanner.proc_io.peer_totals())
            sightings = engine.observe(contacts)
            sightings += engine.feed_listeners_opened(opened)
            sightings += engine.feed_states(states)
            sightings += engine.feed_proc_io(proc_bytes)
            sightings += engine.feed_dns(dns.drain_queries())
            engine.record_lifecycles(scanner.lifecycle_rows)
            engine.flush()
            # What a log should say: each finding once per run.
            found = [s for s in sightings if s["announce"]]
            agg.add(contacts)

            if args.json:
                emit_scan_json(passes, contacts, listeners, opened, closed,
                               states, proc_bytes, rules, lifecycles=scanner.lifecycle_rows,
                               findings=found)
            else:
                for listener in filter(is_notable_listener, opened):
                    print(f"  [+] PORT OPENED  {describe_listener(listener)}", file=out)
                for listener in filter(is_notable_listener, closed):
                    print(f"  [-] port closed  {describe_listener(listener)}", file=out)

            if args.watch:
                verdict = max(verdict, _watch_report(contacts, opened, rules,
                                                     args.notify, out))
                _integrity_report(contacts, integrity_seen, args.notify, out)
                _findings_report(found, args.notify, out)

            if deadline is not None and time.time() >= deadline:
                break
            time.sleep(args.interval if forever
                       else min(args.interval, max(0.0, deadline - time.time())))
    except KeyboardInterrupt:
        print("  interrupted", file=out)
    finally:
        for monitor in monitors:
            monitor.stop()
        engine.close()

    rows = agg.rows()
    world = [l for l in listeners if l.get("exposure") == EXPOSURE_WORLD]
    print(f"{APP_NAME} v{APP_VERSION} headless — {passes} pass(es) over {args.duration:.0f}s", file=out)
    print(f"  contacts  : {len(rows)}", file=out)
    print(f"  listeners : {len(listeners)} ({len(world)} reachable from any interface)", file=out)
    print("  states    : " + (", ".join(f"{k} {v}" for k, v in sorted(states.items())) or "—"), file=out)
    if monitors:
        print(f"  events    : {events.received} socket close(s) seen between scans"
              f" ({events.state})", file=out)
        print(f"  dns names : {dns.state}"
              + (f", {len(domains)} learned" if len(domains) else ""), file=out)
    talkers = scanner.proc_io.top(5)
    if talkers:
        print("  talkers   : " + ", ".join(f"{n} {human_bytes(v)}" for n, v in talkers), file=out)
    # Not `flags`: that column also carries ✓ labels for allowed rows, and an
    # allowed contact printed under [!] is the opposite of what allow means.
    flagged = [r for r in rows if r.get("alerts")]
    for row in flagged:
        print(f"  [!] {row['ip']}:{row['port']} — {' '.join(row['alerts'])}", file=out)
    counts = engine.findings.counts()
    if len(engine.findings):
        print(f"  findings  : {len(engine.findings)} ({counts['open']} open: "
              f"{counts[ALERT]} alert, {counts[WARN]} warn, {counts[INFO]} info)", file=out)
    if args.watch:
        print(f"  verdict   : exit {verdict} ("
              + {EXIT_OK: "nothing flagged",
                 EXIT_WATCHLIST: "watchlist hit",
                 EXIT_EXPOSURE: "port exposed to the world"}[verdict] + ")",
              file=out)

    if args.export:
        path = args.export
        try:
            if path.lower().endswith(".json"):
                write_contacts_json(path, rows)
            else:
                write_contacts_csv(path, rows)
        except OSError as e:
            print(f"[!] export failed: {e}", file=sys.stderr)
            return EXIT_ERROR
        print(f"  exported  : {path}", file=out)
    return verdict
