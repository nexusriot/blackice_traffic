"""Health transitions use elapsed time, not changes to the system clock."""
import os
import unittest
from unittest import mock

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ.setdefault("BLACKICE_NO_MONITORS", "1")  # no live ss -E / resolvectl in unit tests
from PyQt6 import QtWidgets
import blackice_traffic as bit

_app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])


class TestMonitoringHealth(unittest.TestCase):
    def setUp(self):
        self.clock = mock.patch.object(bit.time, "monotonic", return_value=100.0)
        self.now = self.clock.start()
        self.widget = bit.MonitoringHealthIndicator()

    def tearDown(self):
        self.widget.timer.stop()
        self.widget.deleteLater()
        self.clock.stop()

    def test_startup_can_become_stale_without_a_first_scan(self):
        self.assertIn("STARTING", self.widget.text())
        self.assertIn("last success: never", self.widget.text())
        self.now.return_value = 111.0
        self.widget.refresh()
        self.assertIn("STALE", self.widget.text())

    def test_success_reports_actual_attribution_even_when_elevated(self):
        self.widget.record_success({"remote": 10, "unattributed": 3, "elevated": 1})
        self.assertIn("LIVE — limited attribution", self.widget.text())
        self.assertIn("7/10 observed remote sockets", self.widget.text())
        self.assertIn("elevated", self.widget.text())
        self.assertIn("does not prove all sockets are visible", self.widget.toolTip())

    def test_failure_preserves_last_success_and_recovery_clears_error(self):
        self.widget.record_success({"remote": 2, "unattributed": 0})
        self.now.return_value = 105.0
        self.widget.record_failure("permission denied")
        self.assertIn("ERROR", self.widget.text())
        self.assertIn("5s ago", self.widget.text())
        self.assertIn("permission denied", self.widget.toolTip())
        self.assertIn("2/2", self.widget.text())
        self.widget.record_success({"remote": 0})
        self.assertIn("LIVE", self.widget.text())
        self.assertNotIn("permission denied", self.widget.toolTip())
        self.assertIn("no remote sockets observed", self.widget.text())

    def test_staleness_respects_interval_and_ignores_wall_clock_jumps(self):
        self.widget.record_success({"remote": 1, "unattributed": 0})
        self.now.return_value = 130.0
        with mock.patch.object(bit.time, "time", return_value=0):
            self.widget.refresh(30.0)
        self.assertIn("LIVE", self.widget.text())
        self.now.return_value = 165.0
        self.widget.refresh()
        self.assertIn("STALE", self.widget.text())
        self.widget.record_success({"remote": 1})
        self.assertIn("LIVE", self.widget.text())
