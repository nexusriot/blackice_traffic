#!/usr/bin/env bash
# Build release artefacts inside a pinned container.
#
#   packaging/build.sh linux     release/blackice_traffic-<ver>-linux-<arch>
#                                release/blackice-traffic_<ver>_<arch>.deb
#   packaging/build.sh windows   release/BlackIce-Traffic-Setup-<ver>-x64.exe
#                                release/blackice_traffic-<ver>-windows-x64-portable.zip
#
# Hermetic in the sense that matters for a release: the toolchain is a
# digest-pinned image with hash-pinned packages (packaging/images.env,
# packaging/lock/), the build step runs with --network none on a copy of the
# source tree (mounted read-only), and nothing from the host's Python, venv or
# PATH is involved. The only host requirement is docker.
#
# What is copied is the working tree as it is — uncommitted changes included,
# with .git, .venv, build/, dist/, release/ and editor state left out — so a
# release should be built from a clean checkout. The MaxMind GeoLite2
# databases are bundled when present in the project root, exactly as the
# local `make deb` does; their licence restricts redistribution.
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$here/.." && pwd)"
# shellcheck source=images.env
. "$here/images.env"
target="${1:?usage: $0 linux|windows}"

case "$target" in
  linux) base="$LINUX_BASE"; user=(--user "$(id -u):$(id -g)") ;;
  # The Wine prefix belongs to root in the image; ownership of the output is
  # handed back to the caller at the end of the inner script.
  windows) base="$WINDOWS_BASE"; user=() ;;
  *) echo "usage: $0 linux|windows" >&2; exit 2 ;;
esac

if ! command -v docker >/dev/null 2>&1; then
  echo "docker is required for release builds (make bin / make deb build on the host)" >&2
  exit 1
fi

version="$(sed -n 's/^APP_VERSION *= *"\(.*\)".*/\1/p' "$root/blackice/__init__.py")"
[ -n "$version" ] || { echo "could not read APP_VERSION" >&2; exit 1; }

# The image tag is a hash of everything that defines the toolchain, so an
# unchanged toolchain is reused from docker's cache and a changed one can
# never be mistaken for the old one.
recipe="$(cat "$here/docker/$target.Dockerfile" "$here/lock/$target.txt"; echo "$base $DEBIAN_SNAPSHOT")"
tag="blackice-build-$target:$(printf '%s' "$recipe" | sha256sum | cut -c1-12)"
if ! docker image inspect "$tag" >/dev/null 2>&1; then
  echo "==> building toolchain image $tag"
  docker build -t "$tag" --build-arg "BASE=$base" --build-arg "DEBIAN_SNAPSHOT=$DEBIAN_SNAPSHOT" \
    -f "$here/docker/$target.Dockerfile" "$here"
fi

out="$root/release"
mkdir -p "$out"
# Timestamps inside the artefacts follow the source, not the wall clock.
epoch="$(git -C "$root" log -1 --format=%ct 2>/dev/null || date +%s)"

echo "==> building $target $version (network: none)"
docker run --rm --network none "${user[@]}" \
  -v "$root:/src:ro" \
  -v "$out:/out" \
  -e HOME=/tmp/home \
  -e VERSION="$version" \
  -e SOURCE_DATE_EPOCH="$epoch" \
  -e HOST_UID="$(id -u)" -e HOST_GID="$(id -g)" \
  "$tag" bash /src/packaging/inner-"$target".sh

( cd "$out" && sha256sum -- * 2>/dev/null | grep -v SHA256SUMS > SHA256SUMS ) || true
echo "==> release/:"
ls -l "$out"
