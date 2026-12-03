"""Offline GeoIP/ASN lookups, "my location" and the bundled world outline."""
import collections
import ipaddress
import json
import os
import struct
import sys
import urllib.error
import urllib.request
from typing import List, Optional, Tuple


from blackice.util.net import is_privateish, normalize_ip
from blackice.util.runtime import resource_path


try:
    import geoip2.database
    HAVE_GEOIP = True
except Exception:
    HAVE_GEOIP = False


_geoip_reader = None


HAVE_ASN = False


_asn_reader = None


def get_public_ip() -> Optional[str]:
    urls = [
        "https://ifconfig.co/ip",
        "https://api.ipify.org",
    ]
    headers = {"User-Agent": "blackice-defender/1.0"}
    for u in urls:
        try:
            req = urllib.request.Request(u, headers=headers)
            with urllib.request.urlopen(req, timeout=5) as r:
                ip = r.read().decode("utf-8", "replace").strip()
                ipaddress.ip_address(ip)  # reject error pages / garbage
                return ip
        except Exception:
            continue
    return None


def geo_online_ipapi() -> Tuple[Optional[float], Optional[float], str]:
    try:
        req = urllib.request.Request(
            "https://ipapi.co/json/",
            headers={"User-Agent": "blackice-defender/1.0"},
        )
        with urllib.request.urlopen(req, timeout=6) as r:
            data = json.loads(r.read().decode("utf-8", "replace"))
            lat = data.get("latitude")
            lon = data.get("longitude")
            city = (data.get("city") or "").strip()
            country = (data.get("country_code") or "").strip()
            label = " ".join([p for p in [city, country] if p]) or "ME"
            if lat is None or lon is None:
                return None, None, label
            return float(lat), float(lon), label
    except Exception:
        return None, None, "ME"


def resolve_my_location() -> Tuple[Optional[float], Optional[float], str]:
    """Geolocate this host: offline GeoIP on the public IP first, then the
    online ipapi fallback. Blocking (network) — run off the GUI thread."""
    lat = lon = None
    label = "ME"

    if HAVE_GEOIP and _geoip_reader is not None:
        ip = get_public_ip()
        if ip:
            try:
                r = _geoip_reader.city(ip)
                lat = r.location.latitude
                lon = r.location.longitude
                city = (r.city.name or "").strip()
                cc = (r.country.iso_code or "").strip()
                label = " ".join([p for p in [city, cc] if p]) or (cc or "ME")
                if lat is not None and lon is not None:
                    lat = float(lat)
                    lon = float(lon)
            except Exception:
                lat = lon = None

    if lat is None or lon is None:
        lat, lon, label2 = geo_online_ipapi()
        label = label2 or label

    return lat, lon, label


#: the source checkout (or PyInstaller bundle) root: blackice/core/sensors/geo.py -> ../../..
_PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))


def close_databases():
    """Drop any loaded readers (tests, or before loading different files)."""
    global _geoip_reader, _asn_reader, HAVE_ASN
    for reader in (_geoip_reader, _asn_reader):
        try:
            if reader is not None:
                reader.close()
        except Exception:
            pass
    _geoip_reader = _asn_reader = None
    HAVE_ASN = False


def init_geoip():
    global _geoip_reader
    if not HAVE_GEOIP:
        return
    db = os.environ.get("GEOIP_DB", "").strip()
    candidates = []
    if db:
        candidates.append(db)
    candidates += [
        "./GeoLite2-City.mmdb",
        os.path.join(_PROJECT_ROOT, "GeoLite2-City.mmdb"),
        os.path.join(os.path.dirname(os.path.abspath(sys.executable)), "GeoLite2-City.mmdb"),
        "/usr/lib/blackice_traffic/GeoLite2-City.mmdb",
        "/usr/share/blackice_traffic/GeoLite2-City.mmdb",
        os.path.expanduser("~/.local/share/blackice_traffic/GeoLite2-City.mmdb"),
    ]
    db = next((p for p in candidates if p and os.path.exists(p)), None)
    if not db:
        return
    try:
        _geoip_reader = geoip2.database.Reader(db)
    except Exception:
        _geoip_reader = None


def init_asn():
    global _asn_reader, HAVE_ASN
    if not HAVE_GEOIP:
        return
    db = os.environ.get("ASN_DB", "").strip()
    candidates = []
    if db:
        candidates.append(db)
    candidates += [
        "./GeoLite2-ASN.mmdb",
        os.path.join(_PROJECT_ROOT, "GeoLite2-ASN.mmdb"),
        os.path.join(os.path.dirname(os.path.abspath(sys.executable)), "GeoLite2-ASN.mmdb"),
        "/usr/lib/blackice_traffic/GeoLite2-ASN.mmdb",
        "/usr/share/blackice_traffic/GeoLite2-ASN.mmdb",
        os.path.expanduser("~/.local/share/blackice_traffic/GeoLite2-ASN.mmdb"),
    ]
    db = next((p for p in candidates if p and os.path.exists(p)), None)
    if not db:
        return
    try:
        _asn_reader = geoip2.database.Reader(db)
        HAVE_ASN = True
    except Exception:
        _asn_reader = None


def geo_lookup(ip: str) -> Tuple[Optional[float], Optional[float], str, str]:
    """(lat, lon, label, country). The country code is returned separately
    because rollups and `country` watchlist rules must not have to parse it
    back out of a human-readable label."""
    ip = normalize_ip(ip)

    if is_privateish(ip):
        try:
            addr = ipaddress.ip_address(ip)
            if addr.is_loopback:
                return None, None, "LOCAL LOOPBACK", ""
            if addr.is_private:
                return None, None, "LOCAL RFC1918 / PRIVATE", ""
            if addr.is_link_local:
                return None, None, "LOCAL LINK-LOCAL", ""
        except Exception:
            pass
        return None, None, "LOCAL / NON-PUBLIC", ""
    if HAVE_GEOIP and _geoip_reader is not None:
        try:
            r = _geoip_reader.city(ip)

            country = (r.country.iso_code or "").strip()
            city = (r.city.name or "").strip()
            region = ""
            if r.subdivisions and len(r.subdivisions) > 0:
                region = (r.subdivisions.most_specific.name or "").strip()

            lat = r.location.latitude
            lon = r.location.longitude

            parts = [p for p in [city, region, country] if p]
            label = " ".join(parts) if parts else (country or "Unknown")

            if lat is None or lon is None:
                return None, None, label, country

            return float(lat), float(lon), label, country
        except Exception:
            pass

    return None, None, "GeoIP unavailable", ""

def asn_lookup(ip: str) -> str:
    if not HAVE_ASN or _asn_reader is None:
        return ""
    try:
        r = _asn_reader.asn(ip)
        org = (r.autonomous_system_organization or "").strip()
        asn_num = r.autonomous_system_number
        if org and asn_num:
            return f"AS{asn_num} {org}"
        return org or (f"AS{asn_num}" if asn_num else "")
    except Exception:
        return ""


class GeoCache:
    """Per-scanner memo for geo_lookup()/asn_lookup().

    Keyed on the reader objects as well as the address, so a database that
    is loaded (or swapped by a test) after the scanner was built is used
    straight away instead of being masked by stale misses."""

    CAPACITY = 8192

    def __init__(self, capacity: int = CAPACITY):
        self.capacity = capacity
        self._geo: "collections.OrderedDict" = collections.OrderedDict()
        self._asn: "collections.OrderedDict" = collections.OrderedDict()

    def _get(self, table, key, compute):
        if key in table:
            table.move_to_end(key)
            return table[key]
        value = table[key] = compute()
        if len(table) > self.capacity:
            table.popitem(last=False)
        return value

    def geo(self, ip: str):
        return self._get(self._geo, (ip, id(_geoip_reader)), lambda: geo_lookup(ip))

    def asn(self, ip: str) -> str:
        return self._get(self._asn, (ip, id(_asn_reader), HAVE_ASN), lambda: asn_lookup(ip))


class WorldOutline:
    """The bundled world outline: Natural Earth 1:110m land, public domain,
    Douglas-Peucker simplified and stored as signed 16-bit degrees times 100.

    119 rings, 2505 points, ten kilobytes — which is the whole point: at world
    scale a coastline is all a dot map needs, so the MAP tab can draw itself
    with no tile server, no web engine and no network."""

    MAGIC = b"BIWM"
    SCALE = 100.0
    ASSET = "world.bin"

    def __init__(self, rings: Optional[List[List[Tuple[float, float]]]] = None):
        self.rings: List[List[Tuple[float, float]]] = rings or []

    def __len__(self) -> int:
        return len(self.rings)

    @property
    def point_count(self) -> int:
        return sum(len(r) for r in self.rings)

    @classmethod
    def parse(cls, data: bytes) -> "WorldOutline":
        if len(data) < 6 or data[:4] != cls.MAGIC:
            raise ValueError("not a world outline")
        off = 4
        (ring_count,) = struct.unpack_from(">H", data, off)
        off += 2
        rings: List[List[Tuple[float, float]]] = []
        for _ in range(ring_count):
            (n,) = struct.unpack_from(">H", data, off)
            off += 2
            coords = struct.unpack_from(">%dh" % (n * 2), data, off)
            off += n * 4
            rings.append([(coords[i * 2] / cls.SCALE, coords[i * 2 + 1] / cls.SCALE)
                          for i in range(n)])
        return cls(rings)

    @classmethod
    def load(cls, path: Optional[str] = None) -> "WorldOutline":
        """Empty rather than raising: a missing outline should degrade the map
        to a grid with dots on it, not stop the tab from opening."""
        path = path or resource_path(cls.ASSET)
        if not path:
            return cls()
        try:
            with open(path, "rb") as f:
                return cls.parse(f.read())
        except (OSError, ValueError, struct.error):
            return cls()
