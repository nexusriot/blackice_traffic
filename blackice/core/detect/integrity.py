"""Where a process runs from: memfd, deleted binaries, scratch directories."""
import os
import re
from typing import List


#: Version- or run-specific path segments that change on an ordinary update
#: and must not make a known program look like a new binary.
_EXE_VOLATILE = (
    (re.compile(r"^/snap/([^/]+)/[^/]+/"), r"/snap/\1/*/"),
    (re.compile(r"^/nix/store/[a-z0-9]{32}-"), "/nix/store/*-"),
    (re.compile(r"^/tmp/\.mount_[^/]+/"), "/tmp/.mount_*/"),
)


def normalize_executable(path) -> str:
    """A binary's identity for the baseline: the path, minus the kernel's
    "(deleted)" marker and minus the snap revision / nix hash / AppImage
    mount name that change every update or every run."""
    path = str(path or "").strip()
    if path.endswith(_DELETED_SUFFIX):
        path = path[:-len(_DELETED_SUFFIX)]
    for pattern, replacement in _EXE_VOLATILE:
        path = pattern.sub(replacement, path, count=1)
    return path


_DELETED_SUFFIX = " (deleted)"


#: tmpfs and world-writable scratch space: anything may write here, nothing
#: installed runs from here.
_SCRATCH_DIRS = ("/tmp", "/var/tmp", "/dev/shm", "/run/shm")


EXE_FLAG_MEMFD = "EXE IN MEMORY (memfd)"


EXE_FLAG_DELETED = "EXE DELETED"


def _appimage_mount(path: str, ismount) -> bool:
    """True for a binary inside a live AppImage FUSE mount (/tmp/.mount_X/).
    Checked against the mount table, not the name: a plain directory called
    .mount_anything is just another file in /tmp."""
    match = re.match(r"^(/tmp/\.mount_[^/]+)/", path)
    return bool(match) and bool(ismount(match.group(1)))


def executable_flags(link: str, exists=os.path.exists,
                     ismount=os.path.ismount) -> List[str]:
    """What is wrong with where a process runs from, given the raw
    /proc/<pid>/exe link text. Empty for anything ordinary or unknown.

    Three things installed software never does and implants commonly do:
    run from an anonymous memory file (fileless execution), run from a binary
    that has been removed from disk, and run out of world-writable scratch
    space. A binary *replaced* on disk — a package upgrade while the program
    is still running — is not flagged: something is at that path again, and
    every desktop has a few of those after an update."""
    link = str(link or "")
    if not link:
        return []
    deleted = link.endswith(_DELETED_SUFFIX)
    path = link[:-len(_DELETED_SUFFIX)] if deleted else link
    if path.startswith("/memfd:"):
        return [EXE_FLAG_MEMFD]
    flags: List[str] = []
    if deleted and not exists(path):
        flags.append(EXE_FLAG_DELETED)
    for root in _SCRATCH_DIRS:
        if path.startswith(root + "/"):
            if not _appimage_mount(path, ismount):
                flags.append(f"EXE IN {root}")
            break
    return flags


def read_exe_link(pid) -> str:
    """Raw /proc/<pid>/exe text. psutil strips the "(deleted)" marker, which
    is precisely the part executable_flags() needs."""
    if not pid:
        return ""
    try:
        return os.readlink(f"/proc/{int(pid)}/exe")
    except (OSError, ValueError):
        return ""
