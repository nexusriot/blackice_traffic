#!/usr/bin/env python3
"""BLACK ICE launcher and compatibility module.

The code lives in the `blackice` package:

    blackice/util  formatting, address classification, resource paths
    blackice/core  sensors, detectors, engine, rules, findings, history (no Qt)
    blackice/ui    PyQt6 tabs, widgets and background threads
    blackice/cli   --headless / --watch / --json / --selftest and main()

Running this file starts the app exactly as before. Importing it still
exposes every name the single-file version had, for scripts written against
it; code that patches module state (GeoIP readers, helpers called by name)
should patch the defining module in the package instead.
"""
import importlib
import importlib.util
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

# A windowed (no-console) Windows build starts with sys.stdout/stderr = None,
# so the first print from --version, --selftest or --headless raised and the
# process died with nothing to show for it. BLACKICE_OUTPUT names a file to
# write that output to instead (the release smoke test reads it); otherwise
# it is discarded and only the exit code speaks.
for _stream in ("stdout", "stderr"):
    if getattr(sys, _stream) is None:
        _target = os.environ.get("BLACKICE_OUTPUT") or os.devnull
        setattr(sys, _stream, open(_target, "a", encoding="utf-8", errors="replace"))

_UTIL = ("fmt", "net", "runtime")
_CORE = ("model", "listeners", "bandwidth", "rollup", "rules", "detect",
         "store", "aggregate", "timeline",
         "sensors.geo", "sensors.lifecycle", "sensors.rdns", "sensors.proctraffic",
         "sensors.sockevents", "sensors.dnswatch", "sensors.scanner", "sensors.proctree")
_UI = ("theme", "config", "workers", "widgets", "dashboard", "listeners_tab",
       "map_tab", "contacts_tab", "stats_tab", "timeline_widget", "history_tab",
       "proctree_tab", "mainwindow")
_CLI = ("headless", "selftest", "main")


def _export(module_name: str):
    module = importlib.import_module(module_name)
    for name, value in vars(module).items():
        if not name.startswith("__"):
            globals()[name] = value


if __name__ != "__main__":
    _export("blackice")
    for _name in _UTIL:
        _export(f"blackice.util.{_name}")
    for _name in _CORE:
        _export(f"blackice.core.{_name}")
    # The GUI half needs PyQt6; without it this still imports for headless use.
    if importlib.util.find_spec("PyQt6") is not None:
        for _name in _UI:
            _export(f"blackice.ui.{_name}")
    for _name in _CLI:
        _export(f"blackice.cli.{_name}")
else:
    from blackice.cli.main import main
    main()
