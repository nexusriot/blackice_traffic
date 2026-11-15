"""A minimal MaxMind DB (.mmdb) writer for tests.

The real GeoLite2 databases are not redistributable, so the GeoIP and ASN
paths were only ever tested against mocks of the geoip2 reader. This writes a
genuine MaxMind DB v2 file (search tree, data section, metadata) that the
real `maxminddb`/`geoip2` readers open, so those paths can be exercised end
to end with networks and answers the test chose.

Format: https://maxmind.github.io/MaxMind-DB/ — IPv6 tree, 24-bit records,
IPv4 networks stored under ::/96 the way the readers expect.

    db = MMDBWriter("GeoLite2-City")
    db.insert("8.8.4.0/24", city_record("Mountain View", "US", 37.4, -122.1))
    db.write("/tmp/city.mmdb")
"""
import ipaddress
import struct
import time
from typing import Dict, List, Optional, Union

METADATA_MARKER = b"\xab\xcd\xefMaxMind.com"
DATA_SEPARATOR = b"\x00" * 16
RECORD_SIZE = 24

# MaxMind DB data types
T_POINTER, T_STRING, T_DOUBLE, T_BYTES, T_UINT16, T_UINT32, T_MAP = 1, 2, 3, 4, 5, 6, 7
T_INT32, T_UINT64, T_UINT128, T_ARRAY, T_BOOL, T_FLOAT = 8, 9, 10, 11, 14, 15


class UInt:
    """An unsigned integer with an explicit width. libmaxminddb (the C
    reader geoip2 uses when available) checks metadata types exactly:
    node_count must be uint32 and build_epoch uint64 even when small."""

    def __init__(self, type_: int, value: int):
        self.type, self.value = type_, int(value)


class Encoder:
    """Data-section encoding. No pointers or deduplication: test databases
    are tiny and correctness is the only thing that matters."""

    def __init__(self):
        self.buf = bytearray()

    def _control(self, type_: int, size: int) -> bytes:
        out = bytearray()
        if size < 29:
            first, ext = size, b""
        elif size < 29 + 256:
            first, ext = 29, bytes([size - 29])
        elif size < 285 + 65536:
            first, ext = 30, (size - 285).to_bytes(2, "big")
        else:
            first, ext = 31, (size - 65821).to_bytes(3, "big")
        if type_ <= 7:
            out.append((type_ << 5) | first)
        else:
            out.append(first)          # type bits 0 = extended
            out.append(type_ - 7)
        out += ext
        return bytes(out)

    def encode(self, value) -> bytes:
        if isinstance(value, UInt):
            raw = value.value.to_bytes((value.value.bit_length() + 7) // 8, "big") if value.value else b""
            return self._control(value.type, len(raw)) + raw
        if isinstance(value, bool):
            return self._control(T_BOOL, int(value))
        if isinstance(value, dict):
            out = bytearray(self._control(T_MAP, len(value)))
            for key, item in value.items():
                out += self.encode(str(key))
                out += self.encode(item)
            return bytes(out)
        if isinstance(value, (list, tuple)):
            out = bytearray(self._control(T_ARRAY, len(value)))
            for item in value:
                out += self.encode(item)
            return bytes(out)
        if isinstance(value, str):
            raw = value.encode("utf-8")
            return self._control(T_STRING, len(raw)) + raw
        if isinstance(value, bytes):
            return self._control(T_BYTES, len(value)) + value
        if isinstance(value, float):
            return self._control(T_DOUBLE, 8) + struct.pack(">d", value)
        if isinstance(value, int):
            if value < 0:
                raw = struct.pack(">i", value)
                return self._control(T_INT32, 4) + raw
            if value < 1 << 32:
                type_ = T_UINT32 if value >= 1 << 16 else T_UINT16
            elif value < 1 << 64:
                type_ = T_UINT64
            else:
                type_ = T_UINT128
            raw = value.to_bytes((value.bit_length() + 7) // 8, "big") if value else b""
            return self._control(type_, len(raw)) + raw
        raise TypeError(f"cannot encode {type(value).__name__}")

    def add(self, value) -> int:
        offset = len(self.buf)
        self.buf += self.encode(value)
        return offset


class _Node:
    __slots__ = ("children",)

    def __init__(self):
        # each child: None (empty), _Node, or ("data", offset)
        self.children: List[Optional[Union["_Node", tuple]]] = [None, None]


class MMDBWriter:
    def __init__(self, database_type: str, description: str = "BLACK ICE test database",
                 languages=("en",)):
        self.database_type = database_type
        self.description = description
        self.languages = list(languages)
        self.root = _Node()
        self.data = Encoder()

    @staticmethod
    def _bits(network: str):
        net = ipaddress.ip_network(network, strict=False)
        if net.version == 4:
            value = int(net.network_address)  # ::a.b.c.d — what readers walk for v4
            length = 96 + net.prefixlen
        else:
            value = int(net.network_address)
            length = net.prefixlen
        return [(value >> (127 - i)) & 1 for i in range(length)]

    def insert(self, network: str, record: dict):
        """Map a network to a record. Later, more specific inserts win for
        their own range; a broader insert over existing subtrees is not
        supported (tests do not need it)."""
        offset = self.data.add(record)
        bits = self._bits(network)
        node = self.root
        for depth, bit in enumerate(bits):
            if depth == len(bits) - 1:
                node.children[bit] = ("data", offset)
                return
            child = node.children[bit]
            if isinstance(child, tuple):
                # split an existing leaf: both halves keep the old data
                split = _Node()
                split.children = [child, child]
                node.children[bit] = split
                child = split
            elif child is None:
                child = node.children[bit] = _Node()
            node = child

    def _number(self) -> List[_Node]:
        order, queue = [], [self.root]
        while queue:
            node = queue.pop(0)
            order.append(node)
            for child in node.children:
                if isinstance(child, _Node):
                    queue.append(child)
        return order

    def build(self) -> bytes:
        nodes = self._number()
        index = {id(n): i for i, n in enumerate(nodes)}
        count = len(nodes)

        def record(child) -> int:
            if child is None:
                return count
            if isinstance(child, tuple):
                return count + 16 + child[1]
            return index[id(child)]

        tree = bytearray()
        for node in nodes:
            for child in node.children:
                value = record(child)
                if value >= 1 << RECORD_SIZE:
                    raise ValueError("database too large for 24-bit records")
                tree += value.to_bytes(3, "big")
        metadata = Encoder().encode({
            "node_count": UInt(T_UINT32, count),
            "record_size": UInt(T_UINT16, RECORD_SIZE),
            "ip_version": UInt(T_UINT16, 6),
            "database_type": self.database_type,
            "languages": self.languages,
            "binary_format_major_version": UInt(T_UINT16, 2),
            "binary_format_minor_version": UInt(T_UINT16, 0),
            "build_epoch": UInt(T_UINT64, int(time.time())),
            "description": {"en": self.description},
        })
        return bytes(tree) + DATA_SEPARATOR + bytes(self.data.buf) + METADATA_MARKER + metadata

    def write(self, path: str) -> str:
        with open(path, "wb") as f:
            f.write(self.build())
        return path


def city_record(city: str, country: str, lat: float, lon: float,
                region: str = "") -> Dict:
    rec = {
        "city": {"geoname_id": UInt(T_UINT32, 1), "names": {"en": city}},
        "country": {"geoname_id": UInt(T_UINT32, 2), "iso_code": country, "names": {"en": country}},
        "location": {"latitude": float(lat), "longitude": float(lon),
                     "accuracy_radius": UInt(T_UINT16, 10)},
    }
    if region:
        rec["subdivisions"] = [{"geoname_id": UInt(T_UINT32, 3), "iso_code": region[:2].upper(),
                                "names": {"en": region}}]
    return rec


def asn_record(number: int, organization: str) -> Dict:
    return {"autonomous_system_number": UInt(T_UINT32, number),
            "autonomous_system_organization": organization}


#: A fixed world for tests: (network, city, country, lat, lon, asn, org)
FIXTURE = (
    ("8.8.4.0/24", "Mountain View", "US", 37.386, -122.084, 15169, "GOOGLE"),
    ("1.1.1.0/24", "Sydney", "AU", -33.869, 151.209, 13335, "CLOUDFLARENET"),
    ("45.90.28.0/22", "Frankfurt", "DE", 50.110, 8.682, 34939, "NEXTDNS"),
    ("77.88.8.0/24", "Moscow", "RU", 55.755, 37.617, 13238, "YANDEX"),
    ("2001:4860::/32", "Mountain View", "US", 37.386, -122.084, 15169, "GOOGLE"),
)


def write_fixture(city_path: str, asn_path: str, rows=FIXTURE):
    """The FIXTURE world as a City and an ASN database."""
    city, asn = MMDBWriter("GeoLite2-City"), MMDBWriter("GeoLite2-ASN")
    for network, name, cc, lat, lon, number, org in rows:
        city.insert(network, city_record(name, cc, lat, lon, region=f"{name} Region"))
        asn.insert(network, asn_record(number, org))
    city.write(city_path)
    asn.write(asn_path)
    return city_path, asn_path
