"""Background QThreads: traffic poller, socket scanner, resolver."""
import collections
import queue
import time
from typing import List, Optional

import psutil
from PyQt6 import QtCore

from blackice.core.sensors.proctraffic import ProcTrafficSampler
from blackice.core.sensors.rdns import RDnsCache, forward_confirmed, reverse_lookup
from blackice.core.sensors.scanner import SocketScanner
from blackice.core.bandwidth import build_snapshot


class RDnsResolver(QtCore.QThread):
    """Resolves PTR records off the GUI thread.

    gethostbyaddr can block for seconds against an unreachable resolver, so it
    can run neither on the GUI thread nor on the scanner thread, whose 3-second
    cadence is what keeps the contact table live."""

    resolved = QtCore.pyqtSignal(str, str)
    #: (ip, the PTR name resolves back to this address)
    fcrdns = QtCore.pyqtSignal(str, bool)

    MAX_QUEUE = 512
    #: forward-confirm every PTR we get back
    VERIFY = True

    def __init__(self, cache: Optional[RDnsCache] = None, parent=None):
        super().__init__(parent)
        self.cache = cache if cache is not None else RDnsCache()
        self._queue: "collections.deque[str]" = collections.deque()
        self._queued: set = set()
        self._stop_evt = QtCore.QWaitCondition()
        self._mtx = QtCore.QMutex()
        self._stop = False

    def request(self, ips: List[str]):
        """Queue addresses that are neither cached nor already pending."""
        self._mtx.lock()
        try:
            for ip in ips:
                if not ip or ip in self._queued or self.cache.get(ip) is not None:
                    continue
                if len(self._queue) >= self.MAX_QUEUE:
                    break
                self._queue.append(ip)
                self._queued.add(ip)
            self._stop_evt.wakeAll()
        finally:
            self._mtx.unlock()

    def stop(self):
        self._mtx.lock()
        self._stop = True
        self._stop_evt.wakeAll()
        self._mtx.unlock()

    _lookup = staticmethod(lambda ip: reverse_lookup(ip))
    _confirm = staticmethod(lambda ip, host: forward_confirmed(ip, host))

    def _next(self) -> Optional[str]:
        self._mtx.lock()
        try:
            while not self._stop and not self._queue:
                self._stop_evt.wait(self._mtx, 500)
            if self._stop:
                return None
            return self._queue.popleft()
        finally:
            self._mtx.unlock()

    def run(self):
        while not self._stop:
            ip = self._next()
            if ip is None:
                break
            host = self._lookup(ip)
            self._mtx.lock()
            self._queued.discard(ip)
            self._mtx.unlock()
            self.cache.put(ip, host)
            if host:
                self.resolved.emit(ip, host)
                if self.VERIFY:
                    self.fcrdns.emit(ip, self._confirm(ip, host))


class TrafficPoller(QtCore.QThread):
    traffic = QtCore.pyqtSignal(dict)

    def __init__(self, interval=1.0, parent=None):
        super().__init__(parent)
        self.interval = interval
        self._stop_evt = QtCore.QWaitCondition()
        self._mtx = QtCore.QMutex()
        self._stop = False
        self._prev = None
        self.hide_virtual = False

    def stop(self):
        self._mtx.lock()
        self._stop = True
        self._stop_evt.wakeAll()
        self._mtx.unlock()

    def set_hide_virtual(self, on: bool):
        self.hide_virtual = bool(on)

    def set_interval(self, secs: float):
        self._mtx.lock()
        self.interval = max(0.2, float(secs))
        self._stop_evt.wakeAll()  # cut the current sleep short
        self._mtx.unlock()

    def _sleep(self, secs: float) -> bool:
        self._mtx.lock()
        try:
            if self._stop:
                return True
            self._stop_evt.wait(self._mtx, int(secs * 1000))
            return self._stop
        finally:
            self._mtx.unlock()

    def run(self):
        self._prev = psutil.net_io_counters(pernic=True)
        prev_t = time.time()
        while not self._stop:
            if self._sleep(self.interval):
                break
            now = psutil.net_io_counters(pernic=True)
            now_t = time.time()
            dt = max(0.2, now_t - prev_t)

            snap = build_snapshot(self._prev, now, dt, hide_virtual=self.hide_virtual)
            self._prev = now
            prev_t = now_t
            self.traffic.emit(snap)


class ConnScanner(QtCore.QThread, SocketScanner):
    points = QtCore.pyqtSignal(list)
    listeners = QtCore.pyqtSignal(list)
    states = QtCore.pyqtSignal(dict)
    event = QtCore.pyqtSignal(str)
    #: {process: (rx_bytes, tx_bytes)} accumulated since startup
    procIo = QtCore.pyqtSignal(dict)
    #: {contact key: (rx_bytes, tx_bytes)} accumulated since startup
    peerIo = QtCore.pyqtSignal(dict)
    #: how much of the last scan this process was allowed to see
    scanStats = QtCore.pyqtSignal(dict)
    scanFailed = QtCore.pyqtSignal(str)
    lifecycles = QtCore.pyqtSignal(list)
    #: {pid: info} for socket owners and their ancestors (PROCS tab)
    processes = QtCore.pyqtSignal(dict)

    def __init__(self, interval=3.0, parent=None, rdns: Optional[RDnsCache] = None,
                 proc_io: Optional[ProcTrafficSampler] = None):
        super().__init__(parent=parent, interval=interval, rdns=rdns, proc_io=proc_io)
        self.collect_processes = True
        self._stop_evt = QtCore.QWaitCondition()
        self._mtx = QtCore.QMutex()
        self._stop = False

    def on_event(self, message: str):
        self.event.emit(message)

    def stop(self):
        self._mtx.lock()
        self._stop = True
        self._stop_evt.wakeAll()
        self._mtx.unlock()

    def _sleep(self, secs: float) -> bool:
        self._mtx.lock()
        try:
            if self._stop:
                return True
            self._stop_evt.wait(self._mtx, int(secs * 1000))
            return self._stop
        finally:
            self._mtx.unlock()

    def set_interval(self, secs: float):
        """Change the cadence and apply it now rather than after the sleep
        already in progress — a user dropping 30s to 1s should not have to
        wait half a minute to find out whether it worked."""
        self._mtx.lock()
        self.interval = max(0.2, float(secs))
        self._stop_evt.wakeAll()
        self._mtx.unlock()

    def run(self):
        while not self._stop:
            pts, listening, states = self._scan_psutil()
            if self.scan_error:
                self.scanFailed.emit(self.scan_error)
                # Keep the last valid snapshot; failure is not an empty scan.
                if self._sleep(self.interval):
                    break
                continue
            self.listeners.emit([lp.__dict__ for lp in listening])
            self.lifecycles.emit(self.lifecycle_rows)
            self.processes.emit(dict(self.process_table))
            self.states.emit(states)
            self.scanStats.emit(dict(self.scan_stats))
            if pts:
                self.points.emit([p.__dict__ for p in pts])
                self.event.emit(f"[+] contacts detected: {len(pts)}")
            was_enabled = self.proc_io.enabled
            self.procIo.emit(self.proc_io.sample())
            self.peerIo.emit(self.proc_io.peer_totals())
            if was_enabled and not self.proc_io.enabled:
                self.event.emit(
                    f"[!] per-process byte accounting disabled: {self.proc_io.error}")
            if self._sleep(self.interval):
                break


class StoreWriter(QtCore.QThread):
    """Run SessionStore writes on their own thread.

    Every commit is an fsync; on the UI thread a slow disk froze the window
    once per scan. Calls are queued in order and executed one by one; reads
    stay on the UI thread (the store serialises access with its own lock),
    and drain() lets anyone who is about to read or close wait for the
    backlog to land first."""

    failed = QtCore.pyqtSignal(str)

    WRITES = ("record_contacts", "record_lifecycles", "record_bytes", "record_sample",
              "record_process_bytes", "record_findings",
              "touch_session", "set_host")

    def __init__(self, store, parent=None):
        super().__init__(parent)
        self.store = store
        self._queue: "queue.Queue" = queue.Queue()

    def submit(self, method: str, *args):
        if method not in self.WRITES:
            raise ValueError(f"not a store write: {method}")
        if not self.store.enabled:
            return
        if not self.isRunning():
            # Not started (tests, shutdown): do it now rather than lose it.
            self._call(method, args)
            return
        self._queue.put((method, args))

    def _call(self, method: str, args):
        try:
            getattr(self.store, method)(*args)
        except Exception as e:  # a writer that dies silently loses history
            self.failed.emit(f"{method}: {e}")

    def run(self):
        while True:
            item = self._queue.get()
            try:
                if item is None:
                    return
                self._call(*item)
            finally:
                self._queue.task_done()

    def drain(self, timeout: float = 5.0) -> bool:
        """Block until everything queued so far has been written."""
        deadline = time.monotonic() + timeout
        with self._queue.all_tasks_done:
            while self._queue.unfinished_tasks:
                left = deadline - time.monotonic()
                if left <= 0:
                    return False
                self._queue.all_tasks_done.wait(left)
        return True

    def stop(self):
        if self.isRunning():
            self._queue.put(None)


class WriterSink:
    """The store's write methods, queued onto a StoreWriter: what the
    DetectionEngine writes history through in the window, so a slow disk
    never stalls the UI thread."""

    def __init__(self, writer: StoreWriter):
        self._writer = writer

    def __getattr__(self, method: str):
        if method not in StoreWriter.WRITES:
            raise AttributeError(method)
        return lambda *args: self._writer.submit(method, *args)


class ThreadBridge(QtCore.QObject):
    """Carries callbacks from plain Python threads (core/sensors/dnswatch,
    core/sensors/sockevents) onto the GUI thread as queued signals."""

    pair = QtCore.pyqtSignal(str, str)
    text = QtCore.pyqtSignal(str)

    def emit_pair(self, a: str, b: str):
        try:
            self.pair.emit(a, b)
        except RuntimeError:  # the window went away first
            pass

    def emit_text(self, value: str):
        try:
            self.text.emit(value)
        except RuntimeError:
            pass
