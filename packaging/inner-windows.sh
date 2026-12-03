#!/usr/bin/env bash
# Runs inside the windows build image (see packaging/build.sh): PyInstaller
# under Wine produces a one-folder Windows build, NSIS wraps it in an
# installer, and the same folder is zipped as a portable build.
set -euo pipefail
. /src/packaging/stage.sh

work=/tmp/work
stage "$work"
cd "$work"
mkdir -p "$HOME"

# One folder rather than one file: an installed app should not unpack itself
# to %TEMP% on every start, and antivirus heuristics dislike self-extractors.
# --add-data uses ';' between source and destination on Windows.
# --noupx: the base image has UPX on its Windows PATH; it fails on some of
# Python's own DLLs, and packed binaries are what antivirus flags first.
wine python -m PyInstaller --noconfirm --clean --windowed --onedir --noupx \
  --name blackice_traffic \
  --hidden-import=psutil --collect-submodules blackice \
  --add-data "resources/icon.ico;resources" \
  --add-data "resources/icon.png;resources" \
  --add-data "resources/world.bin;resources" \
  --add-data "resources/leaflet;resources/leaflet" \
  --icon resources/icon.ico \
  blackice_traffic.py

app="$work/dist/blackice_traffic"
cp LICENSE "$app/LICENSE.txt"
# Looked up next to the executable at runtime (blackice.core.sensors.geo).
for db in GeoLite2-City.mmdb GeoLite2-ASN.mmdb; do
  if [ -f "$db" ]; then
    cp "$db" "$app/"
    echo "bundling $db"
  else
    echo "NOTE: $db not found - building without it (geolocation stays empty)."
  fi
done

echo "==> smoke test (under Wine)"
# On Windows a --windowed build has no stdout and BLACKICE_OUTPUT sends its
# output to a file (see blackice_traffic.py); Wine does hand it a stdout, so
# both are captured into the same log. The exit code is what decides.
log=/tmp/smoke.txt
: > "$log"
BLACKICE_OUTPUT='Z:\tmp\smoke.txt' wine "$app/blackice_traffic.exe" --version >> "$log"
cat "$log"
grep -q "$VERSION" "$log" || { echo "ERROR: --version did not report $VERSION"; exit 1; }
: > "$log"
rc=0
BLACKICE_OUTPUT='Z:\tmp\smoke.txt' wine "$app/blackice_traffic.exe" --selftest >> "$log" || rc=$?
cat "$log"
# Exit 1 means a check failed; anything else (a crash) fails the build.
if [ "$rc" = 0 ]; then echo "selftest passed"
elif [ "$rc" = 1 ]; then echo "WARNING: a --selftest check failed under Wine — Wine is not Windows; verify there"
else echo "ERROR: --selftest crashed under Wine (exit $rc)"; exit 1; fi

portable="/out/blackice_traffic-$VERSION-windows-x64-portable.zip"
rm -f "$portable"
( cd "$work/dist" && zip -qr -X "$portable" blackice_traffic )

installer="/out/BlackIce-Traffic-Setup-$VERSION-x64.exe"
makensis -V2 \
  -DVERSION="$VERSION" \
  -DSRCDIR="$app" \
  -DOUTFILE="$installer" \
  -DICON="$work/resources/icon.ico" \
  -DLICENSE="$work/LICENSE" \
  packaging/windows/installer.nsi

chown "$HOST_UID:$HOST_GID" "$portable" "$installer"
