"""Where bundled resources live, and how to run a streaming subprocess."""
import os
import sys
from typing import Optional


def resource_path(*names: str) -> Optional[str]:
    """Locate a bundled resource across dev, PyInstaller and installed layouts."""
    bases = [
        getattr(sys, "_MEIPASS", ""),
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
        os.path.dirname(os.path.abspath(sys.executable)),
        "/usr/lib/blackice_traffic",
        "/usr/share/blackice_traffic",
        os.path.expanduser("~/.local/share/blackice_traffic"),
        os.getcwd(),
    ]
    for base in bases:
        if not base:
            continue
        for name in names:
            for cand in (os.path.join(base, name), os.path.join(base, "resources", name)):
                if os.path.exists(cand):
                    return cand
    return None


def line_buffered(command):
    """Prefix `stdbuf -oL` when available: into a pipe, ss and resolvectl
    block-buffer their output, so events would arrive kilobytes late."""
    import shutil
    command = list(command)
    stdbuf = shutil.which("stdbuf")
    return [stdbuf, "-oL"] + command if stdbuf else command
