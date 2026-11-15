"""Monitoring failures must never masquerade as successful empty scans."""
import contextlib
import io
import os
import tempfile
import unittest
from unittest import mock

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ.setdefault("BLACKICE_NO_MONITORS", "1")  # no live ss -E / resolvectl in unit tests
import blackice_traffic as bit
from blackice.cli import headless as bheadless


class TestScanFailures(unittest.TestCase):
    def test_scanner_recovers_after_enumeration_error(self):
        scanner = bit.ConnScanner()
        with mock.patch.object(bit.psutil, "net_connections",
                               side_effect=[PermissionError("denied"), []]):
            scanner._scan_psutil()
            self.assertIn("denied", scanner.scan_error)
            scanner._scan_psutil()
            self.assertEqual(scanner.scan_error, "")

    def test_worker_does_not_publish_failed_snapshot(self):
        scanner = bit.ConnScanner()
        listeners, states, stats = [], [], []
        failures = []
        scanner.scanFailed.connect(failures.append)
        scanner.listeners.connect(listeners.append)
        scanner.states.connect(states.append)
        scanner.scanStats.connect(stats.append)
        with mock.patch.object(bit.psutil, "net_connections",
                               side_effect=[PermissionError("denied"), []]), \
             mock.patch.object(scanner, "_sleep", side_effect=[False, True]), \
             mock.patch.object(scanner.proc_io, "sample", return_value={}):
            scanner.run()
        self.assertEqual(listeners, [[]])
        self.assertEqual(states, [{}])
        self.assertEqual(len(stats), 1)
        self.assertEqual(len(failures), 1)
        self.assertIn("denied", failures[0])

    def test_headless_scan_failure_is_error_without_success_record_or_export(self):
        with tempfile.TemporaryDirectory() as directory:
            export = os.path.join(directory, "contacts.json")
            args = bit.build_arg_parser().parse_args(
                ["--headless", "--json", "--export", export])
            stdout, stderr = io.StringIO(), io.StringIO()
            with mock.patch.object(bit.psutil, "net_connections",
                                   side_effect=PermissionError("denied")), \
                 mock.patch.object(bheadless, "default_watchlist_path",
                                   return_value=os.path.join(directory, "absent")), \
                 contextlib.redirect_stdout(stdout), contextlib.redirect_stderr(stderr):
                self.assertEqual(bit.run_headless(args), bit.EXIT_ERROR)
            self.assertEqual(stdout.getvalue(), "")
            self.assertIn("denied", stderr.getvalue())
            self.assertFalse(os.path.exists(export))

    def test_bad_watchlists_fail_before_scanning(self):
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, "watchlist")
            for content in (None, b"unknown invalid\n", b"\xff"):
                with self.subTest(content=content):
                    if content is not None:
                        with open(path, "wb") as stream:
                            stream.write(content)
                    args = bit.build_arg_parser().parse_args(
                        ["--headless", "--watchlist", path])
                    with mock.patch.object(bit.psutil, "net_connections") as scan, \
                         contextlib.redirect_stderr(io.StringIO()):
                        self.assertEqual(bit.run_headless(args), bit.EXIT_ERROR)
                    scan.assert_not_called()

    def test_optional_missing_watchlist_is_allowed(self):
        with tempfile.TemporaryDirectory() as directory:
            self.assertEqual(bit.RuleSet.load(os.path.join(directory, "absent")).errors, [])
