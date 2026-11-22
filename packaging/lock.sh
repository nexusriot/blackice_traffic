#!/usr/bin/env bash
# Regenerate the hash-pinned dependency locks the release images install from.
#
#   packaging/lock.sh            both
#   packaging/lock.sh linux      packaging/lock/linux.txt
#   packaging/lock.sh linux-arm64 packaging/lock/linux-arm64.txt (qemu; not in "both")
#   packaging/lock.sh windows    packaging/lock/windows.txt
#
# Needs the network (it resolves and downloads wheels). The release builds
# themselves do not: they install from these files when the image is built
# and run the build with --network none. Re-run after changing
# requirements.txt, and commit the result.
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$here/.." && pwd)"
# shellcheck source=images.env
. "$here/images.env"
want="${1:-both}"

lock_linux() {
  local name="${1:-linux}" plat=()
  [ "$name" = linux-arm64 ] && plat=(--platform linux/arm64)
  echo "==> locking $name deps in $LINUX_BASE"
  docker run --rm "${plat[@]}" -v "$root:/src:ro" -v "$here/lock:/lock" "$LINUX_BASE" bash -euc '
    pip install -q --disable-pip-version-check --root-user-action=ignore \
        --only-binary=:all: -r /src/requirements.txt
    pip freeze --all --exclude pip --exclude wheel > /tmp/frozen.txt
    python /src/packaging/lock_hashes.py /tmp/frozen.txt > /lock/'"$name"'.txt
    chown '"$(id -u):$(id -g)"' /lock/'"$name"'.txt'
}

lock_windows() {
  echo "==> locking windows deps in $WINDOWS_BASE"
  # PyQt6-WebEngine is left out on Windows: it is only the MAP tab's optional
  # ONLINE mode, and Chromium roughly doubles the installer.
  docker run --rm -v "$root:/src:ro" -v "$here/lock:/lock" "$WINDOWS_BASE" bash -euc '
    grep -v "^PyQt6-WebEngine" /src/requirements.txt > /tmp/req.txt
    cp /tmp/req.txt "$WINEPREFIX/drive_c/req.txt"
    cp /src/packaging/lock_hashes.py "$WINEPREFIX/drive_c/lock_hashes.py"
    wine python -m pip install -q --disable-pip-version-check --only-binary=:all: \
        -r "C:\\req.txt" 2>/dev/null
    wine python -m pip freeze --all --exclude pip --exclude wheel 2>/dev/null \
        | tr -d "\r" > "$WINEPREFIX/drive_c/frozen.txt"
    wine python "C:\\lock_hashes.py" "C:\\frozen.txt" 2>/dev/null | tr -d "\r" > /lock/windows.txt
    chown '"$(id -u):$(id -g)"' /lock/windows.txt'
}

case "$want" in
  linux) lock_linux ;;
  linux-arm64) lock_linux linux-arm64 ;;
  windows) lock_windows ;;
  both) lock_linux; lock_windows ;;
  *) echo "usage: $0 [linux|linux-arm64|windows|both]" >&2; exit 2 ;;
esac
for f in "$here"/lock/*.txt; do
  echo "    $(basename "$f"): $(grep -c -- '--hash' "$f") packages"
done
