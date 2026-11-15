import collections
import csv
import os
import tempfile
import unittest
from unittest import mock

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
os.environ.setdefault("BLACKICE_NO_MONITORS", "1")  # no live ss -E / resolvectl in unit tests
from PyQt6 import QtWidgets
import blackice_traffic as bit

_app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])


def point(**kw):
    row = dict(proto='tcp', local_ip='192.168.1.2', local_port=5000,
               ip='8.8.8.8', port=443, pid=123, process_started=100.0,
               executable='/usr/bin/client', process='client', ts=1000.0)
    row.update(kw)
    return row


class TestLifecycle(unittest.TestCase):
    def test_persistent_close_and_reconnect(self):
        tracker = bit.ConnectionLifecycleTracker()
        first = tracker.update([point()], 1000)[0]
        self.assertEqual(first['lifecycle'], 'existing')
        ongoing = tracker.update([point()], 1300)[0]
        self.assertEqual(ongoing['connection_id'], first['connection_id'])
        self.assertEqual(ongoing['lifecycle'], 'ongoing')
        closed = tracker.update([], 1400)[0]
        self.assertEqual(closed['last_seen'], 1300)
        self.assertEqual(closed['closed_at'], 1400)
        opened = tracker.update([point()], 1500)[0]
        self.assertEqual(opened['lifecycle'], 'opened')
        self.assertNotEqual(opened['connection_id'], first['connection_id'])

    def test_pid_reuse_and_shared_endpoint_stay_separate(self):
        tracker = bit.ConnectionLifecycleTracker()
        rows = tracker.update([point(), point(pid=456, executable='/opt/other')], 1000)
        self.assertEqual(len({r['connection_id'] for r in rows}), 2)
        rows = tracker.update([point(process_started=200.0)], 1100)
        self.assertEqual(sum(r['lifecycle'] == 'closed' for r in rows), 2)
        self.assertEqual(sum(r['lifecycle'] == 'opened' for r in rows), 1)

    def test_failure_gap_and_unknown_owner_do_not_create_beacon_events(self):
        tracker = bit.ConnectionLifecycleTracker()
        tracker.update([], 1000)
        tracker.continuous = False
        self.assertEqual(tracker.update([point()], 1100)[0]['lifecycle'], 'existing')
        rows = tracker.update([point(pid=0, process_started=0)], 1200)
        self.assertNotIn('opened', [r['lifecycle'] for r in rows])

    def test_beacon_ignores_persistent_socket_but_detects_new_lifetimes(self):
        tab = bit.ConnectionsTab()
        tab.resolve_hosts = False
        try:
            for i in range(9):
                tab.add_points([point(ts=1000 + i * 300, lifecycle='ongoing')])
            self.assertIsNone(tab.beacons.verdict('tcp:8.8.8.8:443'))
            for i in range(9):
                tab.observe_only([point(ts=4000 + i * 300, lifecycle='opened')])
            self.assertIsNotNone(tab.beacons.verdict('tcp:8.8.8.8:443'))
        finally:
            tab.deleteLater()

    def test_failure_does_not_close_active_connections(self):
        tracker = bit.ConnectionLifecycleTracker()
        first = tracker.update([point()], 1000)[0]
        tracker.continuous = False
        recovered = tracker.update([point()], 1200)[0]
        self.assertEqual(recovered['connection_id'], first['connection_id'])
        self.assertIsNone(recovered['closed_at'])
        self.assertEqual(recovered['lifecycle'], 'ongoing')

    def test_scanner_detects_reconnect_inside_contact_dedupe_window(self):
        Addr = collections.namedtuple('Addr', 'ip port')
        Conn = collections.namedtuple('Conn', 'type laddr raddr status pid')
        conn = Conn(bit.socket.SOCK_STREAM, Addr('192.168.1.2', 5000),
                    Addr('8.8.8.8', 443), 'ESTABLISHED', 123)
        scanner = bit.ConnScanner()
        with mock.patch.object(bit.psutil, 'net_connections', side_effect=[[conn], [], [conn]]), \
             mock.patch.object(scanner, '_proc_name', return_value='client'), \
             mock.patch.object(scanner, '_proc_identity', return_value=('/usr/bin/client', 100.0)), \
             mock.patch.object(bit.time, 'time', return_value=1000):
            first = scanner._scan_psutil()[0][0]
            scanner._scan_psutil()
            self.assertEqual(scanner.lifecycle_rows[0]['lifecycle'], 'closed')
            second = scanner._scan_psutil()[0][0]
        self.assertEqual(second.lifecycle, 'opened')
        self.assertNotEqual(first.connection_id, second.connection_id)


class TestIdentityHistory(unittest.TestCase):
    def test_identity_history_survives_reopen_and_exports_separate_owners(self):
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'history.db')
            store = bit.SessionStore(path)
            self.assertTrue(store.open())
            tracker = bit.ConnectionLifecycleTracker()
            rows = tracker.update([point(), point(pid=456, executable='/opt/other')], bit.time.time())
            store.record_lifecycles(rows)
            store.close()
            self.assertTrue(store.open())
            self.assertEqual({r['pid'] for r in store.recent_lifecycles()}, {123, 456})
            tab = bit.HistoryTab(store)
            try:
                tab.identity_mode.setChecked(True)
                self.assertEqual(tab.model.rowCount(), 2)
                export = os.path.join(directory, 'history.csv')
                tab.export_csv(export)
                with open(export, newline='') as f:
                    data = list(csv.DictReader(f))
                self.assertEqual({r['Executable'] for r in data}, {'/usr/bin/client', '/opt/other'})
                self.assertEqual(len({r['Connection ID'] for r in data}), 2)
                store.clear()
                self.assertEqual(store.recent_lifecycles(), [])
            finally:
                tab.deleteLater()
                store.close()

    def test_upgrade_preserves_legacy_contacts(self):
        import sqlite3
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'legacy.db')
            with sqlite3.connect(path) as db:
                for statement in bit.SessionStore.SCHEMA:
                    if 'connection_history' not in statement:
                        db.execute(statement)
                db.execute("INSERT INTO contacts (ip, port, proto, first_seen, last_seen) VALUES (?,?,?,?,?)",
                           ('8.8.8.8', 443, 'tcp', bit.time.time(), bit.time.time()))
            store = bit.SessionStore(path)
            self.assertTrue(store.open())
            self.assertEqual(store.recent()[0]['ip'], '8.8.8.8')
            rows = bit.ConnectionLifecycleTracker().update([point()], bit.time.time())
            store.record_lifecycles(rows)
            self.assertEqual(len(store.recent_lifecycles()), 1)
            store.close()

    def test_retention_and_disabled_store(self):
        with tempfile.TemporaryDirectory() as directory:
            store = bit.SessionStore(os.path.join(directory, 'history.db'))
            tracker = bit.ConnectionLifecycleTracker()
            rows = tracker.update([point()], 1000)
            store.record_lifecycles(rows)
            self.assertFalse(os.path.exists(store.path))
            store.open()
            store.record_lifecycles(rows)
            store.purge()
            self.assertEqual(store.recent_lifecycles(), [])
            store.close()
