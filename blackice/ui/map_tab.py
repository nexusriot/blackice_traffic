"""The MAP tab: native offline map and optional Leaflet view."""
import collections
import json
import math
import os
import threading
import time
from typing import Dict, List, Optional, Tuple

from PyQt6 import QtCore, QtGui, QtWidgets
from PyQt6.QtCore import Qt

from blackice import APP_NAME, APP_VERSION
from blackice.core.sensors.geo import WorldOutline, resolve_my_location
from blackice.core.timeline import WINDOWS, density, has_coordinates, replay_frame
from blackice.util.fmt import clamp
from blackice.util.runtime import resource_path
from blackice.ui.theme import AMBER, BG, GRID, HackerFont, PHOSPHOR, PHOSPHOR_DIM, _hacker_button


try:
    from PyQt6 import QtWebEngineWidgets
    from PyQt6.QtWebEngineCore import QWebEnginePage  # noqa: F401
    HAVE_WEBENGINE = True
except Exception:
    QtWebEngineWidgets = None
    HAVE_WEBENGINE = False


LEAFLET_HTML = r"""
<!doctype html>
<html>
<head>
  <meta charset="utf-8"/>
  <meta name="viewport" content="width=device-width, initial-scale=1"/>
  <title>BLACK ICE MAP</title>
  __LEAFLET_CSS__
  <style>
    html, body { height:100%; margin:0; background:#050a06; }
    #map { height:100%; }
    .leaflet-popup-content-wrapper, .leaflet-popup-tip {
      background:#07100a; color:#00ff66; border:1px solid #0b2a12;
      font-family: "DejaVu Sans Mono", monospace;
    }
    .leaflet-control-attribution { display:none; }
  </style>
</head>
<body>
<div id="map"></div>
__LEAFLET_JS__
<script>
  const map = L.map('map', { zoomControl: true }).setView([20, 0], 2);
  L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png', { maxZoom: 19 }).addTo(map);

  const markers = new Map();

  // Every string reaching a popup comes from outside: a GeoIP city or org
  // name, or the label ipapi.co returned. bindPopup() parses a string as
  // HTML, so it is handed a text node instead.
  function asText(s) {
    const node = document.createElement('span');
    node.textContent = s == null ? '' : String(s);
    return node;
  }

  let me = null;
  let meMarker = null;
  let rayLayer = L.layerGroup().addTo(map);

  function setMyLocation(obj) {
    if (!obj || obj.lat == null || obj.lon == null) return;
    me = { lat: obj.lat, lon: obj.lon, label: obj.label || "ME" };

    if (!meMarker) {
      meMarker = L.circleMarker([me.lat, me.lon], {
        radius: 8, weight: 2, color: "#ff9900",
        fillColor: "#ff9900", fillOpacity: 0.35
      }).addTo(map);
      meMarker.bindPopup(asText(me.label));
    } else {
      meMarker.setLatLng([me.lat, me.lon]);
      meMarker.setPopupContent(asText(me.label));
    }
  }

  function clearRays() { rayLayer.clearLayers(); }

  function clearMe() {
    if (meMarker) { map.removeLayer(meMarker); meMarker = null; }
    me = null;
    clearRays();
  }

  function focusMe(zoom) {
    if (me) map.flyTo([me.lat, me.lon], zoom || 8);
  }

  function redrawRays() {
    clearRays();
    if (!me) return;
    for (const [key, m] of markers.entries()) {
      const ll = m.getLatLng();
      if (Math.abs(ll.lat) < 1e-6 && Math.abs(ll.lng) < 1e-6) continue;
      const line = L.polyline([[me.lat, me.lon], [ll.lat, ll.lng]], {
        color: "#ff9900", weight: 1.6, opacity: 0.55
      });
      line.addTo(rayLayer);
    }
  }

  function upsertPoints(points) {
    for (const p of points) {
      const key = `${p.proto}:${p.ip}:${p.port}`;
      const lat = p.lat || 0;
      const lon = p.lon || 0;
      const label = p.label || key;

      if (markers.has(key)) {
        const m = markers.get(key);
        m.setLatLng([lat, lon]);
        m.setPopupContent(asText(label));
      } else {
        const m = L.circleMarker([lat, lon], {
          radius: 6, weight: 2, color: "#00ff66",
          fillColor: "#00ff66", fillOpacity: 0.25
        }).addTo(map);
        m.bindPopup(asText(label));
        markers.set(key, m);
      }
    }
    redrawRays();
  }

  window.BLACKICE = { upsertPoints, setMyLocation, redrawRays, clearRays, clearMe, focusMe };
</script>
</body>
</html>
"""


LEAFLET_CDN = "https://unpkg.com/leaflet@1.9.4/dist/"


LEAFLET_ASSETS = ("leaflet.css", "leaflet.js")


def _leaflet_asset(name: str) -> Optional[str]:
    path = resource_path(os.path.join("leaflet", name), name)
    if not path:
        return None
    try:
        with open(path, encoding="utf-8") as f:
            return f.read()
    except OSError:
        return None


def leaflet_html() -> Tuple[str, bool]:
    """(page, vendored). Inlines the bundled Leaflet when it is there.

    ONLINE mode used to pull its JavaScript from a CDN every time the tab
    opened — a third party able to change the code running inside a security
    tool, on every launch. Leaflet is BSD-2-Clause and 160 KB; it ships in
    resources/leaflet with its licence. Tiles still come from OpenStreetMap,
    which is what ONLINE mode is for, but the code no longer does.

    Inlined rather than linked because QWebEngineView.setHtml() has no base
    URL to resolve a relative path against. Falls back to the CDN if the
    vendored copy is missing, and says which it used."""
    css = _leaflet_asset("leaflet.css")
    js = _leaflet_asset("leaflet.js")
    if css is not None and js is not None:
        return (LEAFLET_HTML
                .replace("__LEAFLET_CSS__", f"<style>{css}</style>")
                .replace("__LEAFLET_JS__", f"<script>{js}</script>"), True)
    return (LEAFLET_HTML
            .replace("__LEAFLET_CSS__",
                     f'<link rel="stylesheet" href="{LEAFLET_CDN}leaflet.css"/>')
            .replace("__LEAFLET_JS__",
                     f'<script src="{LEAFLET_CDN}leaflet.js"></script>'), False)


class WorldMapWidget(QtWidgets.QWidget):
    """Offline world map drawn with QPainter.

    Deliberately not a web view: the Leaflet map needs a tile server to draw
    anything, renders in a separate process so snapshots come out black, and
    cannot be told anything until its page has finished loading. None of that
    is true here."""

    MIN_ZOOM = 1.0
    MAX_ZOOM = 12.0
    # Every dot is redrawn on every repaint, and ray mode draws a line per dot
    # as well, so an uncapped set turns a long session into a slideshow.
    MAX_POINTS = 2000
    # Below this zoom a hundred dots on one city are a single blob, so they
    # are rolled up by the network that owns them instead.
    CLUSTER_ZOOM = 3.0
    CLUSTER_GRID = 5.0

    def __init__(self, outline: Optional[WorldOutline] = None, parent=None):
        super().__init__(parent)
        self.outline = outline if outline is not None else WorldOutline()
        self.setMinimumSize(200, 150)
        self.setMouseTracking(True)
        self.setAutoFillBackground(True)
        pal = self.palette()
        pal.setColor(QtGui.QPalette.ColorRole.Window, BG)
        self.setPalette(pal)
        self._points: Dict[str, dict] = {}
        self._me: Optional[dict] = None
        self.show_rays = False
        self.cluster = True
        self.zoom = 1.0
        self.pan_x = 0.0
        self.pan_y = 0.0
        self._drag: Optional[QtCore.QPoint] = None
        #: shown bottom-left instead of the live caption while replaying
        self.replay_caption = ""

    # ---- data -----------------------------------------------------------

    def replace_points(self, points: List[dict]):
        """Show exactly these points (a replay frame), dropping the rest."""
        self._points.clear()
        self.set_points(points)

    def snapshot_points(self) -> List[dict]:
        return list(self._points.values())

    def set_points(self, points: List[dict]):
        for p in points:
            lat = float(p.get("lat", 0.0) or 0.0)
            lon = float(p.get("lon", 0.0) or 0.0)
            if abs(lat) < 1e-6 and abs(lon) < 1e-6:
                continue
            key = f"{p.get('proto')}:{p.get('ip')}:{p.get('port')}"
            self._points.pop(key, None)  # re-insert so dicts keep arrival order
            self._points[key] = p
        while len(self._points) > self.MAX_POINTS:
            self._points.pop(next(iter(self._points)))
        self.update()

    def clear_points(self):
        self._points.clear()
        self.update()

    def set_me(self, me: Optional[dict]):
        self._me = me
        self.update()

    def set_rays(self, on: bool):
        self.show_rays = bool(on)
        self.update()

    def point_count(self) -> int:
        return len(self._points)

    def set_cluster(self, on: bool):
        self.cluster = bool(on)
        self.update()

    def clustering(self) -> bool:
        """Rolled up only while zoomed out — zoom in and the individual
        endpoints come back, which is the whole reason to zoom in."""
        return self.cluster and self.zoom < self.CLUSTER_ZOOM

    def clusters(self) -> List[dict]:
        """Contacts grouped by owning network, positioned at the mean of
        their members.

        ASN is the right grouping because it is what the dots actually have
        in common: forty markers on Ashburn are one Amazon, and saying
        "AS16509 · 40" is the fact the map was being asked for. Contacts with
        no ASN — no ASN database loaded, or a network that has none — fall
        back to a coarse geographic cell so they are still rolled up rather
        than drawn forty times on one pixel."""
        groups: "collections.OrderedDict[str, dict]" = collections.OrderedDict()
        for point in self._points.values():
            lat = float(point.get("lat", 0.0) or 0.0)
            lon = float(point.get("lon", 0.0) or 0.0)
            asn = str(point.get("asn", "") or "").strip()
            if asn:
                key = asn.split(" ", 1)[0].upper()
                name = asn
            else:
                cell_lat = math.floor(lat / self.CLUSTER_GRID) * self.CLUSTER_GRID
                cell_lon = math.floor(lon / self.CLUSTER_GRID) * self.CLUSTER_GRID
                key = f"@{cell_lat:.0f},{cell_lon:.0f}"
                name = ""
            group = groups.get(key)
            if group is None:
                group = {"key": key, "name": name, "count": 0,
                         "lat_sum": 0.0, "lon_sum": 0.0, "members": []}
                groups[key] = group
            group["count"] += 1
            group["lat_sum"] += lat
            group["lon_sum"] += lon
            if len(group["members"]) < 12:
                group["members"].append(point)

        out: List[dict] = []
        for group in groups.values():
            n = group["count"]
            lat = group["lat_sum"] / n
            lon = group["lon_sum"] / n
            if group["name"]:
                label = f"{group['name']} — {n} contact(s)"
            else:
                label = f"{n} contact(s) near ({lat:.1f}, {lon:.1f})"
            sample = ", ".join(f"{m.get('ip')}:{m.get('port')}"
                               for m in group["members"][:6])
            if sample:
                label += f"\n{sample}" + (" …" if n > 6 else "")
            out.append({"key": group["key"], "label": label, "count": n,
                        "lat": lat, "lon": lon})
        return sorted(out, key=lambda c: -c["count"])

    @staticmethod
    def cluster_radius(count: int) -> float:
        return min(16.0, 4.0 + 2.2 * math.sqrt(max(1, count) - 1))

    # ---- projection -----------------------------------------------------

    def project(self, lon: float, lat: float) -> Tuple[float, float]:
        w, h = self.width(), self.height()
        x = (lon + 180.0) / 360.0 * w * self.zoom + self.pan_x
        y = (90.0 - lat) / 180.0 * h * self.zoom + self.pan_y
        return x, y

    def clamp_pan(self):
        """Keep the projected world covering the viewport so panning cannot
        strand the user in empty space beside the map."""
        w, h = self.width(), self.height()
        min_x = w - w * self.zoom
        min_y = h - h * self.zoom
        self.pan_x = clamp(self.pan_x, min(min_x, 0.0), 0.0)
        self.pan_y = clamp(self.pan_y, min(min_y, 0.0), 0.0)

    def set_zoom(self, zoom: float, anchor: Optional[QtCore.QPointF] = None):
        old = self.zoom
        self.zoom = clamp(zoom, self.MIN_ZOOM, self.MAX_ZOOM)
        if anchor is not None and old:
            scale = self.zoom / old
            self.pan_x = anchor.x() - (anchor.x() - self.pan_x) * scale
            self.pan_y = anchor.y() - (anchor.y() - self.pan_y) * scale
        self.clamp_pan()
        self.update()

    def focus_on(self, lat: float, lon: float, zoom: float = 4.0):
        self.zoom = clamp(zoom, self.MIN_ZOOM, self.MAX_ZOOM)
        w, h = self.width(), self.height()
        self.pan_x = w / 2.0 - (lon + 180.0) / 360.0 * w * self.zoom
        self.pan_y = h / 2.0 - (90.0 - lat) / 180.0 * h * self.zoom
        self.clamp_pan()
        self.update()

    def reset_view(self):
        self.zoom = 1.0
        self.pan_x = self.pan_y = 0.0
        self.update()

    # ---- interaction ----------------------------------------------------

    def wheelEvent(self, e):
        steps = e.angleDelta().y() / 120.0
        if steps:
            self.set_zoom(self.zoom * (1.25 ** steps), e.position())
        e.accept()

    def mousePressEvent(self, e):
        if e.button() == Qt.MouseButton.LeftButton:
            self._drag = e.pos()

    def mouseMoveEvent(self, e):
        if self._drag is not None:
            delta = e.pos() - self._drag
            self._drag = e.pos()
            self.pan_x += delta.x()
            self.pan_y += delta.y()
            self.clamp_pan()
            self.update()
            return
        hit = self.point_at(e.pos())
        self.setToolTip(hit.get("label", "") if hit else "")

    def mouseReleaseEvent(self, e):
        self._drag = None

    def mouseDoubleClickEvent(self, e):
        self.reset_view()

    def point_at(self, pos: QtCore.QPoint, radius: float = 8.0) -> Optional[dict]:
        """The nearest contact (or cluster) within `radius` pixels, for hover
        tooltips. Hit-testing has to follow whatever is actually drawn, or the
        tooltip names an endpoint the user cannot see."""
        best = None
        best_d = radius * radius
        candidates = self.clusters() if self.clustering() else self._points.values()
        for p in candidates:
            x, y = self.project(float(p.get("lon", 0.0)), float(p.get("lat", 0.0)))
            d = (x - pos.x()) ** 2 + (y - pos.y()) ** 2
            if d <= best_d:
                best_d = d
                best = p
        return best

    # ---- painting -------------------------------------------------------

    def paintEvent(self, e):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing, True)
        p.fillRect(self.rect(), BG)
        w, h = self.width(), self.height()

        p.setPen(QtGui.QPen(GRID, 1))
        for lon in range(-180, 181, 30):
            x, _ = self.project(lon, 0)
            p.drawLine(QtCore.QPointF(x, 0), QtCore.QPointF(x, h))
        for lat in range(-90, 91, 30):
            _, y = self.project(0, lat)
            p.drawLine(QtCore.QPointF(0, y), QtCore.QPointF(w, y))

        p.setPen(QtGui.QPen(PHOSPHOR_DIM, 1))
        for ring in self.outline.rings:
            poly = QtGui.QPolygonF([QtCore.QPointF(*self.project(lon, lat))
                                    for lon, lat in ring])
            p.drawPolyline(poly)

        me_pt = None
        if self._me:
            me_pt = self.project(float(self._me.get("lon", 0.0)),
                                 float(self._me.get("lat", 0.0)))

        clustered = self.clustering()
        drawn = self.clusters() if clustered else list(self._points.values())

        if me_pt and self.show_rays:
            p.setPen(QtGui.QPen(QtGui.QColor(255, 153, 0, 140), 1))
            for point in drawn:
                x, y = self.project(float(point.get("lon", 0.0)),
                                    float(point.get("lat", 0.0)))
                p.drawLine(QtCore.QPointF(*me_pt), QtCore.QPointF(x, y))

        p.setPen(QtGui.QPen(PHOSPHOR, 1))
        p.setBrush(QtGui.QBrush(QtGui.QColor(0, 255, 102, 70)))
        for point in drawn:
            x, y = self.project(float(point.get("lon", 0.0)),
                                float(point.get("lat", 0.0)))
            if clustered:
                r = self.cluster_radius(point["count"])
            else:
                # Replay frames carry how many lifetimes hit the endpoint and
                # how long ago it went quiet; live points carry neither.
                r = self.cluster_radius(int(point.get("lifetimes", 1) or 1))
                fade = float(point.get("fade", 0.0) or 0.0)
                if fade or point.get("lifetimes"):
                    alpha = int(255 * (1.0 - 0.8 * fade))
                    edge = QtGui.QColor(AMBER if point.get("exe_flags") else PHOSPHOR)
                    edge.setAlpha(alpha)
                    fill = QtGui.QColor(edge)
                    fill.setAlpha(alpha // 3)
                    p.setPen(QtGui.QPen(edge, 1))
                    p.setBrush(QtGui.QBrush(fill))
            p.drawEllipse(QtCore.QPointF(x, y), r, r)

        if clustered:
            p.setBrush(Qt.BrushStyle.NoBrush)
            p.setFont(HackerFont.mono(8, bold=True))
            p.setPen(QtGui.QPen(AMBER))
            for point in drawn:
                if point["count"] < 2:
                    continue
                x, y = self.project(float(point.get("lon", 0.0)),
                                    float(point.get("lat", 0.0)))
                r = self.cluster_radius(point["count"])
                p.drawText(QtCore.QPointF(x + r + 2, y + 3), str(point["count"]))

        if me_pt:
            p.setPen(QtGui.QPen(QtGui.QColor("#ff9900"), 2))
            p.setBrush(QtGui.QBrush(QtGui.QColor(255, 153, 0, 90)))
            p.drawEllipse(QtCore.QPointF(*me_pt), 6.0, 6.0)

        p.setBrush(Qt.BrushStyle.NoBrush)
        p.setFont(HackerFont.mono(9))
        p.setPen(QtGui.QPen(PHOSPHOR_DIM))
        note = "OFFLINE OUTLINE" if len(self.outline) else "OUTLINE MISSING"
        rollup = (f" · {len(drawn)} clusters (zoom past {self.CLUSTER_ZOOM:.0f}x to split)"
                  if clustered else "")
        if self.replay_caption:
            p.setPen(QtGui.QPen(AMBER))
            p.drawText(8, h - 8, f"{self.replay_caption}{rollup} · zoom {self.zoom:.1f}x")
            return
        p.drawText(8, h - 8,
                   f"{note} · {len(self._points)} contacts{rollup}"
                   f" · zoom {self.zoom:.1f}x"
                   " · wheel zoom, drag pan, double-click reset")


class LocateBridge(QtCore.QObject):
    """Marshals locate-worker results back onto the GUI thread."""
    located = QtCore.pyqtSignal(float, float, str)
    failed = QtCore.pyqtSignal(str)


class MapTab(QtWidgets.QWidget):
    snapshotRequested = QtCore.pyqtSignal()
    #: raised whenever something here is about to reach a third party
    externalLookup = QtCore.pyqtSignal(str)

    MAX_PENDING_JS = 64
    MODES = ("OFFLINE", "ONLINE")

    def __init__(self):
        super().__init__()

        self.setAutoFillBackground(True)
        pal = self.palette()
        pal.setColor(QtGui.QPalette.ColorRole.Window, BG)
        self.setPalette(pal)

        self.title = QtWidgets.QLabel("NET TRACE MAP — REMOTE CONTACTS")
        self.title.setFont(HackerFont.mono(14, bold=True))
        self.title.setStyleSheet("color:#00ff66;")

        self.hint = QtWidgets.QLabel(
            "NOTE: markers need GeoIP to be meaningful. Set GEOIP_DB=GeoLite2-City.mmdb for offline coordinates."
        )
        self.mode_combo = QtWidgets.QComboBox()
        self.mode_combo.setFont(HackerFont.mono(9))
        self.mode_combo.addItems(self.MODES)
        self.mode_combo.setToolTip(
            "OFFLINE draws a bundled world outline and needs no network.\n"
            "ONLINE adds OpenStreetMap tiles, which does reach the internet."
        )
        self.mode_combo.setStyleSheet(
            "QComboBox { background: #07100a; color:#00aa44; border: 1px solid #0b2a12; padding: 2px; }"
            "QAbstractItemView { background: #07100a; color:#00ff66; selection-background-color:#0b2a12; }"
        )
        self.hint.setFont(HackerFont.mono(9))
        self.hint.setStyleSheet("color:#00aa44;")

        self._page_ready = False
        self._pending_js: List[str] = []

        if HAVE_WEBENGINE:
            self.web = QtWebEngineWidgets.QWebEngineView()
            self.web.loadFinished.connect(self._on_load_finished)
            page, self.leaflet_vendored = leaflet_html()
            self.web.setHtml(page)
        else:
            self.web = QtWidgets.QLabel(
                "QtWebEngine not installed.\n\nInstall PyQt6-WebEngine to enable the MAP tab."
            )
            self.web.setWordWrap(True)
            self.web.setAlignment(Qt.AlignmentFlag.AlignCenter)
            self.web.setFont(HackerFont.mono(11))
            self.web.setStyleSheet("color:#ffcc33; background:#07100a; border:1px solid #0b2a12; padding:20px;")
            self._page_ready = True  # nothing to wait for; _exec_js no-ops
            self.leaflet_vendored = False

        self.world = WorldMapWidget(WorldOutline.load())

        # Both maps are kept fed so switching is instant; only one is shown.
        self.stack = QtWidgets.QStackedWidget()
        self.stack.addWidget(self.world)
        self.stack.addWidget(self.web)
        # A QStackedWidget's implicit minimum is the widest of all its pages,
        # shown or not, so the web view (or the long "not installed" notice)
        # set a floor the map pane could not be dragged below — which also
        # meant a saved splitter position narrower than that floor was
        # silently ignored on restore.
        self.stack.setMinimumWidth(200)
        self.mode_combo.currentTextChanged.connect(self.set_mode)

        self.list = QtWidgets.QPlainTextEdit()
        self.list.setReadOnly(True)
        self.list.setMaximumBlockCount(5000)
        self.list.setFont(HackerFont.mono(10))
        self.list.setStyleSheet(
            "QPlainTextEdit { background:#07100a; color:#00ff66; border:1px solid #0b2a12; }"
        )

        self.split = QtWidgets.QSplitter(Qt.Orientation.Horizontal)
        self.split.addWidget(self.stack)
        self.split.addWidget(self.list)
        self.split.setSizes([700, 300])

        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(12, 12, 12, 12)
        layout.addWidget(self.title)
        layout.addWidget(self.hint)
        layout.addWidget(self.split, 1)

        self.version = QtWidgets.QLabel(f"{APP_NAME} v{APP_VERSION}")
        self.version.setFont(HackerFont.mono(8))
        self.version.setStyleSheet("color:#0b2a12;")

        footer = QtWidgets.QHBoxLayout()
        footer.addStretch(1)
        footer.addWidget(self.version)

        layout.addLayout(footer)

        self.me_enable = QtWidgets.QCheckBox("Show my location + rays")
        self.me_enable.setFont(HackerFont.mono(10))
        self.me_enable.setStyleSheet("color:#ffcc33;")

        self.cluster_enable = QtWidgets.QCheckBox("Cluster by ASN")
        self.cluster_enable.setFont(HackerFont.mono(10))
        self.cluster_enable.setChecked(True)
        self.cluster_enable.setToolTip(
            "While zoomed out, roll contacts up by the network that owns them.\n"
            "Zoom past 3x to see individual endpoints again.")
        self.cluster_enable.setStyleSheet("QCheckBox { color:#00aa44; }")
        self.cluster_enable.toggled.connect(self.world.set_cluster)

        self.me_refresh = QtWidgets.QPushButton("Locate me now")
        self.focus_btn = QtWidgets.QPushButton("⌖ MY LOCATION")
        for b in (self.me_refresh, self.focus_btn):
            b.setFont(HackerFont.mono(10))
            b.setStyleSheet(
                "QPushButton { background:#07100a; color:#ff9900; border:1px solid #0b2a12; padding:6px 10px; }"
                "QPushButton:hover { border:1px solid #ff9900; }"
                "QPushButton:disabled { color:#664400; }"
            )

        self.snapshot_btn = _hacker_button("◉ SNAPSHOT")
        self.snapshot_btn.clicked.connect(self.snapshotRequested.emit)

        row = QtWidgets.QHBoxLayout()
        row.addWidget(self.me_enable)
        row.addWidget(self.cluster_enable)
        row.addWidget(self.me_refresh)
        row.addWidget(self.focus_btn)
        row.addStretch(1)
        mode_lbl = QtWidgets.QLabel("MAP:")
        mode_lbl.setFont(HackerFont.mono(9))
        mode_lbl.setStyleSheet("color:#00aa44;")
        row.addWidget(mode_lbl)
        row.addWidget(self.mode_combo)
        row.addSpacing(12)
        row.addWidget(self.snapshot_btn)

        layout.addLayout(row)
        layout.addLayout(self._build_replay_bar())
        self.me_enable.toggled.connect(self._on_me_toggled)
        self.me_refresh.clicked.connect(lambda: self.locate_me(focus=False))
        self.focus_btn.clicked.connect(lambda: self.locate_me(focus=True))
        self._me_obj = None
        self._locating = False
        self._focus_pending = False
        self._bridge = LocateBridge(self)
        self._bridge.located.connect(self._on_located)
        self._bridge.failed.connect(self._on_locate_failed)

    # ---- history replay ---------------------------------------------------

    #: (label, seconds of wall time to play the whole window)
    PLAYBACK = (("PLAY IN 20s", 20), ("PLAY IN 60s", 60), ("PLAY IN 3m", 180))
    SLIDER_STEPS = 1000
    TICK_MS = 100

    def _build_replay_bar(self) -> QtWidgets.QHBoxLayout:
        combo_css = (
            "QComboBox { background: #07100a; color:#00aa44; border: 1px solid #0b2a12; padding: 2px; }"
            "QAbstractItemView { background: #07100a; color:#00ff66; selection-background-color:#0b2a12; }")
        self.store = None
        self._replay_rows: List[dict] = []
        self._replay_start = self._replay_end = 0.0
        self._live_saved: Optional[List[dict]] = None
        self._live_held: List[dict] = []
        self._page_before_replay = 0

        self.replay_enable = QtWidgets.QCheckBox("⟲ REPLAY HISTORY")
        self.replay_enable.setFont(HackerFont.mono(10))
        self.replay_enable.setStyleSheet("QCheckBox { color:#ffcc33; }")
        self.replay_enable.setToolTip(
            "Draw recorded socket lifetimes instead of the live view.\n"
            "Needs ▤ HISTORY; uses the offline map. Live scanning carries on underneath.")
        self.replay_window = QtWidgets.QComboBox()
        self.replay_window.addItems([f"LAST {label}" for label, _s in WINDOWS])
        self.replay_window.setCurrentIndex(2)
        self.replay_speed = QtWidgets.QComboBox()
        self.replay_speed.addItems([label for label, _s in self.PLAYBACK])
        self.replay_speed.setCurrentIndex(1)
        for combo in (self.replay_window, self.replay_speed):
            combo.setFont(HackerFont.mono(9))
            combo.setStyleSheet(combo_css)
        self.replay_heat = QtWidgets.QCheckBox("WHOLE WINDOW")
        self.replay_heat.setFont(HackerFont.mono(9))
        self.replay_heat.setStyleSheet("QCheckBox { color:#00aa44; }")
        self.replay_heat.setToolTip("Every endpoint contacted in the window at once,\n"
                                    "sized by how many socket lifetimes it had")
        self.replay_play = _hacker_button("▶ PLAY")
        self.replay_slider = QtWidgets.QSlider(Qt.Orientation.Horizontal)
        self.replay_slider.setRange(0, self.SLIDER_STEPS)
        self.replay_slider.setValue(self.SLIDER_STEPS)
        self.replay_label = QtWidgets.QLabel("")
        self.replay_label.setFont(HackerFont.mono(9))
        self.replay_label.setStyleSheet("color:#ffcc33;")
        self.replay_label.setMinimumWidth(150)
        self._replay_timer = QtCore.QTimer(self)
        self._replay_timer.setInterval(self.TICK_MS)
        self._replay_timer.timeout.connect(self._replay_tick)

        self.replay_enable.toggled.connect(self.set_replay)
        self.replay_window.currentTextChanged.connect(lambda _t: self._reload_replay())
        self.replay_heat.toggled.connect(lambda _on: self._render_replay())
        self.replay_slider.valueChanged.connect(lambda _v: self._render_replay())
        self.replay_play.clicked.connect(self._toggle_play)

        bar = QtWidgets.QHBoxLayout()
        bar.addWidget(self.replay_enable)
        bar.addWidget(self.replay_window)
        bar.addWidget(self.replay_heat)
        bar.addWidget(self.replay_play)
        bar.addWidget(self.replay_speed)
        bar.addWidget(self.replay_slider, 1)
        bar.addWidget(self.replay_label)
        self._set_replay_controls(False)
        return bar

    def _set_replay_controls(self, on: bool):
        for w in (self.replay_window, self.replay_heat, self.replay_play,
                  self.replay_speed, self.replay_slider, self.replay_label):
            w.setEnabled(on)

    def set_store(self, store):
        """The history database to replay from (None or closed disables it)."""
        self.store = store
        available = store is not None and store.enabled
        self.replay_enable.setEnabled(available)
        if not available:
            self.replay_enable.setToolTip("Turn on ▤ HISTORY to replay what has been recorded.")
            if self.replay_enable.isChecked():
                self.replay_enable.setChecked(False)
        else:
            self.replay_enable.setToolTip(
                "Draw recorded socket lifetimes instead of the live view.\n"
                "Uses the offline map. Live scanning carries on underneath.")

    def replaying(self) -> bool:
        return self.replay_enable.isChecked()

    def set_replay(self, on: bool):
        if on and not (self.store is not None and self.store.enabled):
            self.replay_enable.blockSignals(True)
            self.replay_enable.setChecked(False)
            self.replay_enable.blockSignals(False)
            self._log("[!] replay needs history recording (▤ HISTORY on the BLACK ICE tab)")
            return
        self._set_replay_controls(on)
        if on:
            self._live_saved = self.world.snapshot_points()
            self._live_held = []
            self._page_before_replay = self.stack.currentIndex()
            self.stack.setCurrentWidget(self.world)
            self._reload_replay()
            self._log("[*] replay ON — showing recorded history; live contacts are held")
            return
        self._replay_timer.stop()
        self.replay_play.setText("▶ PLAY")
        self.world.replay_caption = ""
        self.world.replace_points(self._live_saved or [])
        if self._live_held:
            self.world.set_points(self._live_held)
        self._live_saved, self._live_held = None, []
        self.stack.setCurrentIndex(self._page_before_replay)
        self._log("[*] replay OFF — back to live")

    def replay_window_seconds(self) -> int:
        idx = self.replay_window.currentIndex()
        return WINDOWS[idx][1] if 0 <= idx < len(WINDOWS) else WINDOWS[2][1]

    def _reload_replay(self):
        if not self.replaying() or self.store is None:
            return
        self._replay_end = time.time()
        self._replay_start = self._replay_end - self.replay_window_seconds()
        self._replay_rows = self.store.lifecycles_between(self._replay_start, self._replay_end)
        self._render_replay()

    def replay_time(self) -> float:
        frac = self.replay_slider.value() / float(self.SLIDER_STEPS)
        return self._replay_start + frac * (self._replay_end - self._replay_start)

    def _render_replay(self):
        if not self.replaying():
            return
        span = self._replay_end - self._replay_start
        if self.replay_heat.isChecked():
            frame = density(self._replay_rows, self._replay_start, self._replay_end)
            caption = f"REPLAY · whole window · {len(frame)} endpoint(s)"
            label = f"{len(frame)} endpoints in window"
        else:
            t = self.replay_time()
            frame = replay_frame(self._replay_rows, t, trail=span / 40.0)
            live = sum(1 for p in frame if not p["fade"])
            stamp = time.strftime("%Y-%m-%d %H:%M", time.localtime(t))
            caption = f"REPLAY {stamp} · {live} live · {len(frame) - live} fading"
            label = f"{stamp} · {live} live"
        mapped = sum(1 for r in self._replay_rows if has_coordinates(r))
        if self._replay_rows and not mapped:
            caption += " · no recorded coordinates (GeoIP was off)"
        self.world.replay_caption = caption
        self.replay_label.setText(label)
        self.world.replace_points(frame)

    def _toggle_play(self):
        if self._replay_timer.isActive():
            self._replay_timer.stop()
            self.replay_play.setText("▶ PLAY")
            return
        if self.replay_slider.value() >= self.SLIDER_STEPS:
            self.replay_slider.setValue(0)
        self.replay_play.setText("❚❚ PAUSE")
        self._replay_timer.start()

    def _replay_tick(self):
        idx = self.replay_speed.currentIndex()
        seconds = self.PLAYBACK[idx][1] if 0 <= idx < len(self.PLAYBACK) else 60
        step = max(1, round(self.SLIDER_STEPS * self.TICK_MS / 1000.0 / seconds))
        value = min(self.SLIDER_STEPS, self.replay_slider.value() + step)
        self.replay_slider.setValue(value)
        if value >= self.SLIDER_STEPS:
            self._replay_timer.stop()
            self.replay_play.setText("▶ PLAY")

    def mode(self) -> str:
        return self.mode_combo.currentText()

    def set_mode(self, mode: str):
        """OFFLINE is the default: it needs no network, it captures correctly
        in a snapshot, and it cannot swallow updates that arrive before a page
        has loaded."""
        if mode not in self.MODES:
            return
        if self.mode_combo.currentText() != mode:
            self.mode_combo.blockSignals(True)
            self.mode_combo.setCurrentText(mode)
            self.mode_combo.blockSignals(False)
        page = self.world if mode == "OFFLINE" else self.web
        if getattr(self, "replay_enable", None) is not None and self.replaying():
            # Replay draws on the native map; apply the choice when it ends.
            self._page_before_replay = self.stack.indexOf(page)
            return
        self.stack.setCurrentWidget(page)

    def _exec_js(self, code: str):
        if HAVE_WEBENGINE and isinstance(self.web, QtWebEngineWidgets.QWebEngineView):
            self.web.page().runJavaScript(code)

    def _js(self, code: str):
        # setHtml() loads asynchronously and Leaflet itself is fetched over the
        # network, so window.BLACKICE does not exist for the first seconds.
        # Queue instead of letting the guard silently swallow the call.
        if not self._page_ready:
            self._pending_js.append(code)
            del self._pending_js[:-self.MAX_PENDING_JS]
            return
        self._exec_js(code)

    def _on_load_finished(self, ok: bool):
        if not ok:
            self._pending_js.clear()
            self._log("[!] map page failed to load")
            return
        self._page_ready = True
        pending, self._pending_js = self._pending_js, []
        for code in pending:
            self._exec_js(code)

    def _log(self, msg: str):
        self.list.appendPlainText(f"{time.strftime('%H:%M:%S')}  {msg}")

    def _push_me_marker(self):
        self.world.set_me(self._me_obj)
        self.world.set_rays(self.me_enable.isChecked())
        payload = json.dumps(self._me_obj)
        self._js(
            "if (window.BLACKICE) { window.BLACKICE.setMyLocation(%s); window.BLACKICE.redrawRays(); }"
            % payload
        )

    def locate_me(self, focus: bool = False):
        """Kick off geolocation in the background; never blocks the GUI."""
        if self._locating:
            self._focus_pending = self._focus_pending or focus
            return
        self._locating = True
        self._focus_pending = focus
        self.me_refresh.setEnabled(False)
        self.focus_btn.setEnabled(False)
        self._log("[*] locating ME ...")
        # Geolocating this host means handing its public address to somebody
        # else. That belongs in the main event log, not only in this tab's
        # own scroller, however the lookup was triggered.
        self.externalLookup.emit(
            "geolocating this host — sending your public IP to ifconfig.co / ipapi.co")
        threading.Thread(target=self._locate_worker, daemon=True).start()

    def _locate_worker(self):
        try:
            lat, lon, label = resolve_my_location()
            if lat is None or lon is None:
                self._bridge.failed.emit(label or "no result")
            else:
                self._bridge.located.emit(lat, lon, label)
        except RuntimeError:
            pass  # widget torn down while the lookup was in flight

    def _on_located(self, lat: float, lon: float, label: str):
        self._locating = False
        self.me_refresh.setEnabled(True)
        self.focus_btn.setEnabled(True)
        focus = self._focus_pending
        self._focus_pending = False

        self._me_obj = {"lat": lat, "lon": lon, "label": f"ME — {label}"}
        self._log(f"[*] ME located: {label} @ ({lat:.3f},{lon:.3f})")

        if focus and not self.me_enable.isChecked():
            self.me_enable.setChecked(True)  # pushes the marker via _on_me_toggled
        elif self.me_enable.isChecked():
            self._push_me_marker()

        if focus:
            self.world.focus_on(lat, lon, 4.0)
            self._js("if (window.BLACKICE) { window.BLACKICE.focusMe(8); }")
            self._log("[*] map focused on ME")

    def _on_locate_failed(self, msg: str):
        self._locating = False
        self._focus_pending = False
        self.me_refresh.setEnabled(True)
        self.focus_btn.setEnabled(True)
        self._log(f"[!] failed to locate ME ({msg})")

    def _on_me_toggled(self, enabled: bool):
        self.world.set_rays(enabled)
        if not enabled:
            self.world.set_me(None)
            self._js("if (window.BLACKICE) { window.BLACKICE.clearMe(); }")
            return
        if self._me_obj is None:
            self.locate_me()
        else:
            self._push_me_marker()

    def push_points(self, points: List[dict]):
        lines = []
        for p in points:
            lines.append(
                f"{time.strftime('%H:%M:%S')}  {p.get('label', '')}  @ ({p.get('lat', 0):.3f},{p.get('lon', 0):.3f})"
            )
        if lines:
            self.list.appendPlainText("\n".join(lines))

        map_points = []
        for p in points:
            lat = float(p.get("lat", 0.0) or 0.0)
            lon = float(p.get("lon", 0.0) or 0.0)
            if abs(lat) < 1e-6 and abs(lon) < 1e-6:
                continue
            map_points.append(p)

        if map_points and self.replaying():
            # Held, not drawn: the replay owns the native map until it ends.
            self._live_held.extend(map_points)
            del self._live_held[:-WorldMapWidget.MAX_POINTS]
            payload = json.dumps(map_points)
            self._js(f"window.BLACKICE && window.BLACKICE.upsertPoints({payload});")
        elif map_points:
            self.world.set_points(map_points)
            payload = json.dumps(map_points)
            self._js(f"window.BLACKICE && window.BLACKICE.upsertPoints({payload});")

        if self.me_enable.isChecked() and self._me_obj is not None:
            self._js("window.BLACKICE && window.BLACKICE.redrawRays();")
