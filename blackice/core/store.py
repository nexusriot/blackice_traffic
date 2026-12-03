"""The optional on-disk history (SQLite)."""
import json
import math
import os
import sqlite3
import threading
import time
from typing import Dict, List, Optional, Tuple


from blackice import APP_VERSION
from blackice.core.detect import ProcessBaseline, base_domain, normalize_executable


def default_history_path() -> str:
    return os.path.join(
        os.path.expanduser("~"), ".local", "share", "blackice", "history.db"
    )


class SessionStore:
    """Optional on-disk history of contacts and bandwidth.

    Off by default and the file is not even created until the user turns it
    on: recording who this machine talks to is exactly the kind of thing that
    should be a deliberate act, matching how config saving already works."""

    #: Version 1: the tables every release since 0.12 has had.
    BASE_SCHEMA = (
        "CREATE TABLE IF NOT EXISTS contacts ("
        " ip TEXT NOT NULL, port INTEGER NOT NULL, proto TEXT NOT NULL,"
        " first_seen REAL NOT NULL, last_seen REAL NOT NULL,"
        " hits INTEGER NOT NULL DEFAULT 1, location TEXT DEFAULT '',"
        " country TEXT DEFAULT '', asn TEXT DEFAULT '', process TEXT DEFAULT '',"
        " host TEXT DEFAULT '', PRIMARY KEY (ip, port, proto))",
        "CREATE INDEX IF NOT EXISTS contacts_last_seen ON contacts(last_seen)",
        "CREATE TABLE IF NOT EXISTS samples ("
        " ts REAL PRIMARY KEY, rx_bps REAL NOT NULL, tx_bps REAL NOT NULL)",
        "CREATE TABLE IF NOT EXISTS sessions ("
        " started REAL PRIMARY KEY, version TEXT, ended REAL)",
        "CREATE TABLE IF NOT EXISTS connection_history ("
        " connection_id TEXT PRIMARY KEY, last_seen REAL NOT NULL, payload TEXT NOT NULL)",
        "CREATE INDEX IF NOT EXISTS connection_history_seen ON connection_history(last_seen)",
    )

    #: Version 2: what each program has talked to, one row per (program,
    #: binary, network, country). `contacts` cannot answer that: it is keyed
    #: on the endpoint and keeps whichever process touched it last, so two
    #: programs sharing a CDN silently overwrite each other's habits.
    HABITS_SCHEMA = (
        "CREATE TABLE IF NOT EXISTS process_habits ("
        " process TEXT NOT NULL, executable TEXT NOT NULL DEFAULT '',"
        " asn TEXT NOT NULL DEFAULT '', country TEXT NOT NULL DEFAULT '',"
        " hits INTEGER NOT NULL DEFAULT 0,"
        " first_seen REAL NOT NULL, last_seen REAL NOT NULL,"
        " PRIMARY KEY (process, executable, asn, country))",
        "CREATE INDEX IF NOT EXISTS process_habits_seen ON process_habits(last_seen)",
    )

    #: Every statement a fresh database ends up with (for tests and tools).
    #: Version 4: who starts each program (parentage baseline) and how much
    #: each program sends per clock hour (upload baseline).
    BEHAVIOUR_SCHEMA = (
        "CREATE TABLE IF NOT EXISTS process_parents ("
        " process TEXT NOT NULL, parent TEXT NOT NULL, hits INTEGER NOT NULL DEFAULT 0,"
        " first_seen REAL NOT NULL, last_seen REAL NOT NULL, PRIMARY KEY (process, parent))",
        "CREATE INDEX IF NOT EXISTS process_parents_seen ON process_parents(last_seen)",
        "CREATE TABLE IF NOT EXISTS process_bytes ("
        " process TEXT NOT NULL, hour REAL NOT NULL, rx INTEGER NOT NULL DEFAULT 0,"
        " tx INTEGER NOT NULL DEFAULT 0, PRIMARY KEY (process, hour))",
        "CREATE INDEX IF NOT EXISTS process_bytes_hour ON process_bytes(hour)",
    )

    #: Version 5: findings and their review state (acknowledged, snoozed),
    #: so what the detectors raised survives a restart until someone looks.
    FINDINGS_SCHEMA = (
        "CREATE TABLE IF NOT EXISTS findings ("
        " key TEXT PRIMARY KEY, kind TEXT NOT NULL, severity TEXT NOT NULL,"
        " subject TEXT NOT NULL, label TEXT NOT NULL, process TEXT NOT NULL DEFAULT '',"
        " first_seen REAL NOT NULL, last_seen REAL NOT NULL, count INTEGER NOT NULL DEFAULT 1,"
        " state TEXT NOT NULL DEFAULT 'open', changed REAL NOT NULL,"
        " snooze_until REAL NOT NULL DEFAULT 0, detail TEXT NOT NULL DEFAULT '{}')",
        "CREATE INDEX IF NOT EXISTS findings_seen ON findings(last_seen)",
    )

    #: Version 6: which domains each program looks up (by registrable domain),
    #: for the per-program DNS baseline. Recorded only when resolver names
    #: are available (root), so a program's domain habits start from zero.
    DOMAINS_SCHEMA = (
        "CREATE TABLE IF NOT EXISTS process_domains ("
        " process TEXT NOT NULL, domain TEXT NOT NULL, hits INTEGER NOT NULL DEFAULT 0,"
        " first_seen REAL NOT NULL, last_seen REAL NOT NULL, PRIMARY KEY (process, domain))",
        "CREATE INDEX IF NOT EXISTS process_domains_seen ON process_domains(last_seen)",
    )

    SCHEMA = BASE_SCHEMA + HABITS_SCHEMA + BEHAVIOUR_SCHEMA + FINDINGS_SCHEMA + DOMAINS_SCHEMA

    #: PRAGMA user_version this code writes; see _MIGRATIONS.
    SCHEMA_VERSION = 6

    RETENTION_DAYS = 30

    #: An open socket's lifecycle row is rewritten at most this often. Opens
    #: and closes are written at once; "still there" is news only now and then.
    LIFECYCLE_REFRESH = 60.0

    def __init__(self, path: Optional[str] = None):
        self.path = path or default_history_path()
        self._db: Optional[sqlite3.Connection] = None
        self.baseline: set = set()
        self.error = ""
        self._session_started: Optional[float] = None
        self._lifecycle_written: Dict[str, float] = {}
        self._parent_seen: set = set()
        # One connection shared by the UI thread (reads) and the writer
        # thread (writes); sqlite3 objects are not safe to use concurrently.
        self._lock = threading.RLock()

    @property
    def enabled(self) -> bool:
        return self._db is not None

    def open(self) -> bool:
        """Create/attach the database and snapshot the baseline. Returns False
        (and records .error) rather than raising: history is a nice-to-have and
        must never stop the app from starting."""
        if self._db is not None:
            return True
        try:
            os.makedirs(os.path.dirname(self.path), exist_ok=True)
            db = sqlite3.connect(self.path, check_same_thread=False)
            db.execute("PRAGMA journal_mode=WAL")
            self.migrate(db)
        except (OSError, sqlite3.Error, RuntimeError) as e:
            self.error = str(e)
            try:
                db.close()
            except Exception:
                pass
            return False
        self._db = db
        self._lifecycle_written = {}
        self._parent_seen = set()
        # The baseline has to be read before this session writes anything,
        # otherwise every contact would immediately look already-known.
        self.baseline = self._read_baseline()
        try:
            self._session_started = time.time()
            db.execute(
                "INSERT OR REPLACE INTO sessions(started, version, ended) VALUES (?,?,?)",
                (self._session_started, APP_VERSION, self._session_started))
            db.commit()
            self.purge()
        except sqlite3.Error as e:
            self.error = str(e)
        return True

    # ---- schema ----------------------------------------------------------

    @staticmethod
    def schema_version(db: sqlite3.Connection) -> int:
        return int(db.execute("PRAGMA user_version").fetchone()[0] or 0)

    @staticmethod
    def _columns(db: sqlite3.Connection, table: str) -> set:
        return {row[1] for row in db.execute(f"PRAGMA table_info({table})")}

    @classmethod
    def migrate(cls, db: sqlite3.Connection):
        """Walk the database from its PRAGMA user_version to SCHEMA_VERSION,
        one numbered step at a time, each in its own transaction.

        A database from a *newer* release is refused rather than written to:
        this code does not know what that release's tables mean, and the user
        can still open it with the version that made it."""
        version = cls.schema_version(db)
        if version > cls.SCHEMA_VERSION:
            raise RuntimeError(
                f"history database is schema v{version}, newer than this release "
                f"understands (v{cls.SCHEMA_VERSION}); not touching it")
        for target in range(version + 1, cls.SCHEMA_VERSION + 1):
            step = cls._MIGRATIONS[target]
            # Explicit BEGIN: the sqlite3 module only opens a transaction on
            # its own for DML, so `with db:` alone would leave a failed
            # step's CREATE/ALTER statements behind, half-applied.
            db.execute("BEGIN")
            try:
                step(db)
                db.execute(f"PRAGMA user_version = {int(target)}")
                db.commit()
            except BaseException:
                db.rollback()
                raise

    @classmethod
    def _to_v1(cls, db: sqlite3.Connection):
        """The pre-versioning layout. Databases written by 0.12 and earlier
        have no sessions.ended column; it is added by checking for it, not by
        trying the ALTER and swallowing whatever error comes back."""
        for stmt in cls.BASE_SCHEMA:
            db.execute(stmt)
        if "ended" not in cls._columns(db, "sessions"):
            db.execute("ALTER TABLE sessions ADD COLUMN ended REAL")

    @classmethod
    def _to_v2(cls, db: sqlite3.Connection):
        """process_habits, seeded from `contacts` so upgrading does not throw
        away what the baseline already learned. That seed inherits the old
        table's flaw — one owner per endpoint, no binary path — but it is the
        only record there is, and new sightings are attributed properly."""
        for stmt in cls.HABITS_SCHEMA:
            db.execute(stmt)
        rows = db.execute(
            "SELECT process, asn, country, hits, first_seen, last_seen"
            " FROM contacts WHERE process != ''").fetchall()
        merged: Dict[Tuple[str, str, str], list] = {}
        for process, asn, country, hits, first, last in rows:
            key = (process, ProcessBaseline.asn_number(asn), str(country or "").upper())
            entry = merged.get(key)
            if entry is None:
                merged[key] = [int(hits or 0), float(first), float(last)]
            else:
                entry[0] += int(hits or 0)
                entry[1] = min(entry[1], float(first))
                entry[2] = max(entry[2], float(last))
        db.executemany(
            "INSERT OR IGNORE INTO process_habits"
            "(process, executable, asn, country, hits, first_seen, last_seen)"
            " VALUES (?, '', ?, ?, ?, ?, ?)",
            [(p, a, c, h, f, l) for (p, a, c), (h, f, l) in merged.items()])

    @classmethod
    def _to_v5(cls, db: sqlite3.Connection):
        """The findings table. Nothing to backfill: findings were never kept."""
        for stmt in cls.FINDINGS_SCHEMA:
            db.execute(stmt)

    @classmethod
    def _to_v6(cls, db: sqlite3.Connection):
        """Per-program domains. Nothing to backfill: contacts keep the PTR
        name, not the name that was looked up."""
        for stmt in cls.DOMAINS_SCHEMA:
            db.execute(stmt)

    FINDING_FIELDS = ("key", "kind", "severity", "subject", "label", "process", "first_seen",
                      "last_seen", "count", "state", "changed", "snooze_until")

    def record_findings(self, rows: List[dict]):
        """Upsert whole finding rows (the registry is the source of truth)."""
        if self._db is None or not rows:
            return
        params = [tuple(r.get(f) for f in self.FINDING_FIELDS)
                  + (json.dumps(r.get("detail") or {}, default=str),) for r in rows]
        try:
            with self._db:
                self._db.executemany(
                    "INSERT OR REPLACE INTO findings(" + ", ".join(self.FINDING_FIELDS)
                    + ", detail) VALUES (" + ",".join("?" * (len(self.FINDING_FIELDS) + 1)) + ")",
                    params)
        except sqlite3.Error as e:
            self.error = str(e)

    def load_findings(self, limit: int = 5000) -> List[dict]:
        """Recorded findings, most recently seen first."""
        if self._db is None:
            return []
        try:
            cur = self._db.execute(
                "SELECT " + ", ".join(self.FINDING_FIELDS) + ", detail FROM findings"
                " ORDER BY last_seen DESC LIMIT ?", (int(limit),))
            rows = cur.fetchall()
        except sqlite3.Error:
            return []
        out = []
        for values in rows:
            row = dict(zip(self.FINDING_FIELDS, values[:-1]))
            try:
                row["detail"] = json.loads(values[-1] or "{}")
            except ValueError:
                row["detail"] = {}
            out.append(row)
        return out

    @classmethod
    def _to_v4(cls, db: sqlite3.Connection):
        """Parent and hourly-upload tables. Nothing to backfill: neither was
        recorded before."""
        for stmt in cls.BEHAVIOUR_SCHEMA:
            db.execute(stmt)

    @classmethod
    def _to_v3(cls, db: sqlite3.Connection):
        """Bytes moved per endpoint, so history says how much as well as who."""
        have = cls._columns(db, "contacts")
        for column in ("rx_bytes", "tx_bytes"):
            if column not in have:
                db.execute(f"ALTER TABLE contacts ADD COLUMN {column} INTEGER NOT NULL DEFAULT 0")

    def touch_session(self, now: Optional[float] = None):
        """Move this session's end marker forward.

        Written as we go rather than only on exit: the interesting case for
        "how long has this machine been watched" is the run that was killed,
        and that run never gets to write anything on the way out."""
        if self._db is None or self._session_started is None:
            return
        try:
            self._db.execute("UPDATE sessions SET ended=? WHERE started=?",
                             (time.time() if now is None else now,
                              self._session_started))
            self._db.commit()
        except sqlite3.Error:
            pass

    def process_profiles(self, limit: int = 256) -> Dict[str, dict]:
        """{process: {asn: set, country: set, exe: set, hits: n}} from the
        per-program record, so a shared endpoint counts for every program that
        used it rather than only the last one."""
        if self._db is None:
            return {}
        try:
            rows = self._db.execute(
                "SELECT process, executable, asn, country, hits FROM process_habits"
                " WHERE process != '' ORDER BY process").fetchall()
        except sqlite3.Error:
            return {}
        profiles: Dict[str, dict] = {}
        cap = ProcessBaseline.MAX_VALUES
        for process, executable, asn, country, hits in rows:
            profile = profiles.get(process)
            if profile is None:
                if len(profiles) >= limit:
                    continue
                profile = profiles[process] = {
                    "asn": set(), "country": set(), "exe": set(), "hits": 0,
                    "domains": set(), "domain_hits": 0}
            profile["hits"] += int(hits or 0)
            for field, value in (("asn", ProcessBaseline.asn_number(asn)),
                                 ("country", str(country or "").upper()),
                                 ("exe", str(executable or ""))):
                if value and len(profile[field]) < cap:
                    profile[field].add(value)
        try:
            rows = self._db.execute(
                "SELECT process, domain, hits FROM process_domains ORDER BY process").fetchall()
        except sqlite3.Error:
            rows = []
        for process, domain, hits in rows:
            profile = profiles.get(process)
            if profile is None:
                continue  # no contacts recorded: nothing to judge it by anyway
            profile["domain_hits"] += int(hits or 0)
            if len(profile["domains"]) < ProcessBaseline.MAX_DOMAINS:
                profile["domains"].add(domain)
        return profiles

    def sessions_summary(self) -> dict:
        """{sessions, first, watched} — runs recorded, when watching began,
        and the total time covered."""
        empty = {"sessions": 0, "first": 0.0, "watched": 0.0}
        if self._db is None:
            return empty
        try:
            row = self._db.execute(
                "SELECT COUNT(*), MIN(started),"
                " TOTAL(MAX(COALESCE(ended, started) - started, 0)) FROM sessions"
            ).fetchone()
        except sqlite3.Error:
            return empty
        if not row or not row[0]:
            return empty
        return {"sessions": int(row[0]), "first": float(row[1] or 0.0),
                "watched": float(row[2] or 0.0)}

    def close(self):
        if self._db is None:
            return
        self.touch_session()
        try:
            self._db.commit()
            self._db.close()
        except sqlite3.Error:
            pass
        self._db = None
        self._session_started = None

    def _read_baseline(self) -> set:
        try:
            return {row[0] for row in self._db.execute("SELECT DISTINCT ip FROM contacts")}
        except sqlite3.Error:
            return set()

    def is_new(self, ip: str) -> bool:
        """True for an address this store has never seen in an earlier run."""
        return bool(ip) and ip not in self.baseline

    def record_contacts(self, points: List[dict]):
        if self._db is None:
            return
        try:
            for p in points:
                ts = float(p.get("ts", time.time()))
                self._db.execute(
                    "INSERT INTO contacts(ip, port, proto, first_seen, last_seen, hits,"
                    " location, country, asn, process, host) VALUES (?,?,?,?,?,1,?,?,?,?,?)"
                    " ON CONFLICT(ip, port, proto) DO UPDATE SET"
                    " last_seen=excluded.last_seen, hits=hits+1,"
                    " location=CASE WHEN excluded.location != '' THEN excluded.location ELSE location END,"
                    " country=CASE WHEN excluded.country != '' THEN excluded.country ELSE country END,"
                    " asn=CASE WHEN excluded.asn != '' THEN excluded.asn ELSE asn END,"
                    " process=CASE WHEN excluded.process != '' THEN excluded.process ELSE process END,"
                    " host=CASE WHEN excluded.host != '' THEN excluded.host ELSE host END",
                    (str(p.get("ip", "")), int(p.get("port", 0)), str(p.get("proto", "")),
                     ts, ts, str(p.get("location", "") or ""), str(p.get("country", "") or ""),
                     str(p.get("asn", "") or ""), str(p.get("process", "") or ""),
                     str(p.get("host", "") or "")),
                )
                process = str(p.get("process", "") or "")
                if process:
                    self._db.execute(
                        "INSERT INTO process_habits(process, executable, asn, country,"
                        " hits, first_seen, last_seen) VALUES (?,?,?,?,1,?,?)"
                        " ON CONFLICT(process, executable, asn, country) DO UPDATE SET"
                        " hits=hits+1, last_seen=excluded.last_seen",
                        (process, normalize_executable(p.get("executable", "")),
                         ProcessBaseline.asn_number(p.get("asn", "")),
                         str(p.get("country", "") or "").upper(), ts, ts))
                domain = base_domain(p.get("domain", ""))
                # Once per socket lifetime: a scan re-sees every open socket,
                # and one long connection is one lookup, not one per scan.
                if process and domain and p.get("lifecycle", "opened") not in ("ongoing", "closed"):
                    self._db.execute(
                        "INSERT INTO process_domains(process, domain, hits, first_seen, last_seen)"
                        " VALUES (?,?,1,?,?) ON CONFLICT(process, domain) DO UPDATE SET"
                        " hits=hits+1, last_seen=excluded.last_seen", (process, domain, ts, ts))
                parent = str(p.get("parent", "") or "")
                instance = (p.get("pid"), p.get("process_started"), process)
                if process and parent and p.get("pid") and instance not in self._parent_seen:
                    # One hit per process *instance*, not per socket or scan:
                    # the baseline counts how often a program was started by
                    # whom, and a browser with 80 sockets started once.
                    self._parent_seen.add(instance)
                    self._db.execute(
                        "INSERT INTO process_parents(process, parent, hits, first_seen, last_seen)"
                        " VALUES (?,?,1,?,?) ON CONFLICT(process, parent) DO UPDATE SET"
                        " hits=hits+1, last_seen=excluded.last_seen", (process, parent, ts, ts))
            self._db.commit()
        except sqlite3.Error as e:
            self.error = str(e)

    def parent_profiles(self, limit: int = 512) -> Dict[str, dict]:
        """{process: {"parents": set, "hits": n}} for ParentageBaseline."""
        if self._db is None:
            return {}
        try:
            rows = self._db.execute(
                "SELECT process, parent, hits FROM process_parents ORDER BY process").fetchall()
        except sqlite3.Error:
            return {}
        out: Dict[str, dict] = {}
        for process, parent, hits in rows:
            profile = out.get(process)
            if profile is None:
                if len(out) >= limit:
                    continue
                profile = out[process] = {"parents": set(), "hits": 0}
            profile["hits"] += int(hits or 0)
            if len(profile["parents"]) < 64:
                profile["parents"].add(parent)
        return out

    def record_process_bytes(self, deltas: Dict[str, Tuple[int, int]], now: Optional[float] = None):
        """Add {process: (rx, tx)} deltas to this clock hour's bucket."""
        if self._db is None or not deltas:
            return
        hour = math.floor((time.time() if now is None else float(now)) / 3600.0) * 3600.0
        params = [(str(p), hour, int(rx), int(tx)) for p, (rx, tx) in deltas.items() if rx or tx]
        if not params:
            return
        try:
            with self._db:
                self._db.executemany(
                    "INSERT INTO process_bytes(process, hour, rx, tx) VALUES (?,?,?,?)"
                    " ON CONFLICT(process, hour) DO UPDATE SET"
                    " rx=rx+excluded.rx, tx=tx+excluded.tx", params)
        except sqlite3.Error as e:
            self.error = str(e)

    def upload_profiles(self, before: Optional[float] = None) -> Dict[str, List[float]]:
        """{process: [tx bytes per recorded hour]} for hours before `before`
        (default: the current hour, which is still filling up)."""
        if self._db is None:
            return {}
        before = (math.floor(time.time() / 3600.0) * 3600.0) if before is None else float(before)
        try:
            rows = self._db.execute(
                "SELECT process, tx FROM process_bytes WHERE hour < ?", (before,)).fetchall()
        except sqlite3.Error:
            return {}
        out: Dict[str, List[float]] = {}
        for process, tx in rows:
            out.setdefault(process, []).append(float(tx or 0))
        return out

    def record_lifecycles(self, rows: List[dict], now: Optional[float] = None):
        """Persist socket lifetimes. Opens and closes are written at once; a
        socket that is merely still open is rewritten at most every
        LIFECYCLE_REFRESH seconds — rewriting every open socket's JSON on
        every scan was hundreds of writes a second on a busy host."""
        if self._db is None:
            return
        now = time.time() if now is None else float(now)
        due = []
        for row in rows:
            cid = row["connection_id"]
            if row.get("lifecycle") == "closed":
                self._lifecycle_written.pop(cid, None)
            else:
                last = self._lifecycle_written.get(cid)
                if (row.get("lifecycle") == "ongoing" and last is not None
                        and now - last < self.LIFECYCLE_REFRESH):
                    continue
                self._lifecycle_written[cid] = now
            due.append(row)
        if not due:
            return
        try:
            with self._db:
                self._db.executemany(
                    "INSERT INTO connection_history VALUES (?,?,?) "
                    "ON CONFLICT(connection_id) DO UPDATE SET "
                    "last_seen=excluded.last_seen, payload=excluded.payload",
                    [(row["connection_id"], row["last_seen"], json.dumps(row, default=str))
                     for row in due])
        except sqlite3.Error as e:
            self.error = str(e)

    def record_bytes(self, deltas: Dict[str, Tuple[int, int]]):
        """Add byte deltas ({"tcp:ip:port": (rx, tx)}) to recorded contacts."""
        if self._db is None or not deltas:
            return
        params = []
        for key, (rx, tx) in deltas.items():
            proto, _, rest = str(key).partition(":")
            ip, _, port = rest.rpartition(":")
            if not ip or not port.isdigit() or not (rx or tx):
                continue
            params.append((int(rx), int(tx), ip, int(port), proto))
        if not params:
            return
        try:
            with self._db:
                self._db.executemany(
                    "UPDATE contacts SET rx_bytes=rx_bytes+?, tx_bytes=tx_bytes+?"
                    " WHERE ip=? AND port=? AND proto=?", params)
        except sqlite3.Error as e:
            self.error = str(e)

    def lifecycles_between(self, start: float, end: float, limit: int = 5000) -> List[dict]:
        """Lifetimes that overlap [start, end], oldest first."""
        if self._db is None:
            return []
        try:
            rows = self._db.execute(
                "SELECT payload FROM connection_history WHERE last_seen >= ?"
                " ORDER BY last_seen DESC LIMIT ?", (float(start), int(limit))).fetchall()
        except sqlite3.Error:
            return []
        out = []
        for (payload,) in rows:
            try:
                row = json.loads(payload)
            except ValueError:
                continue
            if float(row.get("first_seen") or 0) <= end:
                out.append(row)
        out.sort(key=lambda r: float(r.get("first_seen") or 0))
        return out

    def samples_between(self, start: float, end: float) -> List[Tuple[float, float, float]]:
        if self._db is None:
            return []
        try:
            return [tuple(r) for r in self._db.execute(
                "SELECT ts, rx_bps, tx_bps FROM samples WHERE ts BETWEEN ? AND ? ORDER BY ts",
                (float(start), float(end)))]
        except sqlite3.Error:
            return []

    def span(self) -> Tuple[float, float]:
        """(earliest, latest) moment anything was recorded; (0, 0) if empty."""
        if self._db is None:
            return (0.0, 0.0)
        try:
            row = self._db.execute(
                "SELECT MIN(started), MAX(COALESCE(ended, started)) FROM sessions").fetchone()
            hist = self._db.execute(
                "SELECT MIN(last_seen), MAX(last_seen) FROM connection_history").fetchone()
        except sqlite3.Error:
            return (0.0, 0.0)
        lows = [v for v in (row[0], hist[0]) if v]
        highs = [v for v in (row[1], hist[1]) if v]
        return (float(min(lows)) if lows else 0.0, float(max(highs)) if highs else 0.0)

    def recent_lifecycles(self, limit: int = 500) -> List[dict]:
        if self._db is None:
            return []
        try:
            return [json.loads(row[0]) for row in self._db.execute(
                "SELECT payload FROM connection_history ORDER BY last_seen DESC LIMIT ?",
                (int(limit),))]
        except (sqlite3.Error, ValueError):
            return []

    def record_sample(self, ts: float, rx_bps: float, tx_bps: float):
        if self._db is None:
            return
        try:
            self._db.execute(
                "INSERT OR REPLACE INTO samples(ts, rx_bps, tx_bps) VALUES (?,?,?)",
                (float(ts), float(rx_bps), float(tx_bps)))
            self._db.commit()
        except sqlite3.Error as e:
            self.error = str(e)

    def set_host(self, ip: str, host: str):
        if self._db is None:
            return
        try:
            self._db.execute("UPDATE contacts SET host=? WHERE ip=?", (host, ip))
            self._db.commit()
        except sqlite3.Error:
            pass

    def purge(self, retention_days: Optional[int] = None):
        days = self.RETENTION_DAYS if retention_days is None else retention_days
        if self._db is None:
            return
        cutoff = time.time() - days * 86400
        try:
            self._db.execute("DELETE FROM contacts WHERE last_seen < ?", (cutoff,))
            self._db.execute("DELETE FROM connection_history WHERE last_seen < ?", (cutoff,))
            self._db.execute("DELETE FROM process_habits WHERE last_seen < ?", (cutoff,))
            self._db.execute("DELETE FROM process_parents WHERE last_seen < ?", (cutoff,))
            self._db.execute("DELETE FROM process_domains WHERE last_seen < ?", (cutoff,))
            self._db.execute("DELETE FROM process_bytes WHERE hour < ?", (cutoff,))
            self._db.execute("DELETE FROM samples WHERE ts < ?", (cutoff,))
            self._db.execute("DELETE FROM findings WHERE last_seen < ?", (cutoff,))
            self._db.commit()
        except sqlite3.Error:
            pass

    def clear(self) -> bool:
        """Drop every recorded contact and sample, keeping the file."""
        if self._db is None:
            return False
        try:
            self._db.execute("DELETE FROM contacts")
            self._db.execute("DELETE FROM connection_history")
            self._db.execute("DELETE FROM process_habits")
            self._db.execute("DELETE FROM process_parents")
            self._db.execute("DELETE FROM process_domains")
            self._db.execute("DELETE FROM process_bytes")
            self._db.execute("DELETE FROM samples")
            self._db.execute("DELETE FROM findings")
            self._db.commit()
        except sqlite3.Error as e:
            self.error = str(e)
            return False
        self.baseline = set()
        return True

    def counts(self) -> Tuple[int, int]:
        """(contacts, bandwidth samples) currently stored."""
        if self._db is None:
            return (0, 0)
        try:
            c = self._db.execute("SELECT COUNT(*) FROM contacts").fetchone()[0]
            s = self._db.execute("SELECT COUNT(*) FROM samples").fetchone()[0]
            return (int(c), int(s))
        except sqlite3.Error:
            return (0, 0)

    def recent(self, limit: int = 500) -> List[dict]:
        if self._db is None:
            return []
        try:
            cur = self._db.execute(
                "SELECT ip, port, proto, first_seen, last_seen, hits, location,"
                " country, asn, process, host, rx_bytes, tx_bytes FROM contacts"
                " ORDER BY last_seen DESC LIMIT ?", (int(limit),))
            cols = [d[0] for d in cur.description]
            return [dict(zip(cols, row)) for row in cur.fetchall()]
        except sqlite3.Error:
            return []


SessionStore._MIGRATIONS = {
    1: SessionStore._to_v1,
    2: SessionStore._to_v2,
    3: SessionStore._to_v3,
    4: SessionStore._to_v4,
    5: SessionStore._to_v5,
    6: SessionStore._to_v6,
}


def _locked(method):
    def wrapper(self, *args, **kwargs):
        with self._lock:
            return method(self, *args, **kwargs)
    wrapper.__name__ = method.__name__
    wrapper.__doc__ = method.__doc__
    wrapper.__wrapped__ = method
    return wrapper


# Every method that touches the connection runs under the store's lock: the
# GUI reads from the UI thread while StoreWriter writes from its own.
for _name in ("open", "close", "touch_session", "process_profiles", "sessions_summary",
              "record_contacts", "record_lifecycles", "record_bytes", "recent_lifecycles",
              "parent_profiles", "record_process_bytes", "upload_profiles",
              "record_findings", "load_findings",
              "lifecycles_between", "samples_between", "span", "record_sample", "set_host",
              "purge", "clear", "counts", "recent"):
    setattr(SessionStore, _name, _locked(getattr(SessionStore, _name)))
