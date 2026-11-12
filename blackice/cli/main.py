"""Command-line entry point."""
import argparse
import sys
from typing import List, Optional


from blackice import APP_BUILD, APP_NAME, APP_VERSION
from blackice.cli.headless import EXIT_EXPOSURE, EXIT_WATCHLIST, run_headless
from blackice.cli.selftest import run_selftest
from blackice.core.geo import init_asn, init_geoip
from blackice.core.rules import default_watchlist_path


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog="blackice_traffic",
        description=f"{APP_NAME} — traffic visualizer (visualization only).")
    p.add_argument("--version", action="version",
                   version=f"{APP_NAME} {APP_VERSION} ({APP_BUILD})")
    p.add_argument("--headless", action="store_true",
                   help="scan without a GUI and print/export the result")
    p.add_argument("--duration", type=float, default=10.0, metavar="SECONDS",
                   help="how long --headless keeps scanning (default: 10)")
    p.add_argument("--interval", type=float, default=3.0, metavar="SECONDS",
                   help="seconds between scans (default: 3)")
    p.add_argument("--export", metavar="PATH",
                   help="write contacts to PATH (.json for JSON, else CSV)")
    p.add_argument("--json", action="store_true",
                   help="stream one NDJSON record per scan to stdout "
                        "(implies --headless; the summary goes to stderr)")
    p.add_argument("--watch", action="store_true",
                   help=f"implies --headless; exit {EXIT_WATCHLIST} on a watchlist "
                        f"hit, {EXIT_EXPOSURE} on a newly world-reachable sensitive "
                        "port. With no positive --duration, runs until interrupted")
    p.add_argument("--notify", action="store_true",
                   help="send a desktop notification (notify-send) for anything "
                        "--watch flags")
    p.add_argument("--resolve", action="store_true",
                   help="reverse-DNS every contact (slower)")
    p.add_argument("--watchlist", metavar="PATH",
                   help=f"watchlist rules file (default: {default_watchlist_path()})")
    p.add_argument("--selftest", action="store_true",
                   help="run internal checks and exit")
    return p


def main(argv: Optional[List[str]] = None):
    args = build_arg_parser().parse_args(argv if argv is not None else sys.argv[1:])

    if args.selftest:
        sys.exit(run_selftest())

    if args.headless or args.json or args.watch:
        init_geoip()
        init_asn()
        sys.exit(run_headless(args))

    init_geoip()
    init_asn()
    # Imported here so --headless, --watch and --selftest run without PyQt6.
    from blackice.ui.mainwindow import run_gui
    sys.exit(run_gui())
