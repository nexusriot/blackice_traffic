#!/usr/bin/env bash
set -euo pipefail

arch="${1:-amd64}"
version="$(sed -n 's/^APP_VERSION *= *"\(.*\)".*/\1/p' blackice/__init__.py)"

if [ -z "$version" ]; then
  echo "ERROR: could not read APP_VERSION from blackice/__init__.py"
  exit 1
fi

echo "building deb for blackice_traffic $version ($arch)"

if ! command -v dpkg-deb >/dev/null 2>&1; then
  echo "ERROR: dpkg-deb not found. Install build tools: sudo apt-get install dpkg-dev"
  exit 1
fi

if [ ! -f blackice_traffic ]; then
  echo "ERROR: ./blackice_traffic binary not found. Run ./build_linux_bin.sh (or make bin) first."
  exit 1
fi

echo "running core test (syntax check)"
python3 -m py_compile blackice_traffic.py && python3 -m compileall -q blackice

project="blackice-traffic_${version}_${arch}"
folder_name="build/$project"
echo "creating $folder_name"
rm -rf "$folder_name"
mkdir -p "$folder_name"
cp -r DEBIAN/ "$folder_name"
bin_dir="$folder_name/usr/bin"
lib_dir="$folder_name/usr/lib/blackice_traffic"
res_dir="$lib_dir/resources"
mkdir -p "$bin_dir" "$lib_dir" "$res_dir"
cp blackice_traffic "$bin_dir"
cp resources/icon.ico "$res_dir"
cp resources/world.bin "$res_dir"
cp -r resources/leaflet "$res_dir/"
cp resources/icon.png "$lib_dir"
# Shipped where desktops look for it, so dpkg owns it: it used to be moved
# there by postinst, which failed wherever /usr/share/applications did not
# exist yet and left a file dpkg could not remove.
mkdir -p "$folder_name/usr/share/applications"
cp resources/blackice_traffic.desktop "$folder_name/usr/share/applications/"
cp LICENSE "$lib_dir"

# The MaxMind databases are not redistributable and are gitignored, so a fresh
# clone has none. They are optional at runtime (the app falls back to no
# geolocation), so package them when present rather than failing the build.
for db in GeoLite2-City.mmdb GeoLite2-ASN.mmdb; do
  if [ -f "$db" ]; then
    cp "$db" "$lib_dir"
    echo "bundling $db"
  else
    echo "NOTE: $db not found - building without it (geolocation stays empty)."
  fi
done

sed -i "s/_version_/$version/g" "$folder_name/DEBIAN/control"

# Measured, not hand-maintained: the bundled binary and the GeoIP database
# both change size regularly and a stale Installed-Size misleads dpkg.
installed_kb="$(du -s -k --exclude=DEBIAN "$folder_name" | cut -f1)"
sed -i "s/_size_/$installed_kb/g" "$folder_name/DEBIAN/control"
if [ "$arch" != "amd64" ]; then
  sed -i "s/Architecture: amd64/Architecture: $arch/g" "$folder_name/DEBIAN/control"
fi

cd build/ && dpkg-deb --build -Z gzip --root-owner-group "$project"
