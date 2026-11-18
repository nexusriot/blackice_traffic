#!/usr/bin/env bash
# Runs inside the linux build image (see packaging/build.sh). Uses the same
# build_linux_bin.sh / build_deb.sh as a local build, so the two cannot drift.
set -euo pipefail
. /src/packaging/stage.sh

work=/tmp/work
stage "$work"
cd "$work"
mkdir -p "$HOME"

# PYTHON set explicitly: the image's interpreter already has the locked
# dependencies; the script must not try to bootstrap a venv (no network).
PYTHON=python NO_BOOTSTRAP=1 ./build_linux_bin.sh
cp dist/blackice_traffic ./blackice_traffic

arch="$(dpkg --print-architecture)"
./build_deb.sh "$arch"

echo "==> smoke test"
./blackice_traffic --version
# --selftest exercises the packaged scanner, store, rules and world outline.
./blackice_traffic --selftest

cp blackice_traffic "/out/blackice_traffic-$VERSION-linux-$arch"
cp "build/blackice-traffic_${VERSION}_${arch}.deb" /out/
