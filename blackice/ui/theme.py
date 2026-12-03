"""Colours, fonts and small styled widgets."""

from PyQt6 import QtGui, QtWidgets
from PyQt6.QtCore import Qt

from blackice.util.runtime import resource_path


PHOSPHOR = QtGui.QColor("#00ff66")


PHOSPHOR_DIM = QtGui.QColor("#00aa44")


BG = QtGui.QColor("#050a06")


GRID = QtGui.QColor("#0b2a12")


RED = QtGui.QColor("#ff3355")


AMBER = QtGui.QColor("#ffcc33")


def is_compact() -> bool:
    """True on a small panel such as the 1280x720 uConsole screen.

    BLACKICE_COMPACT=1/0 forces it either way."""
    import os
    forced = os.environ.get("BLACKICE_COMPACT")
    if forced in ("0", "1"):
        return forced == "1"
    screen = QtGui.QGuiApplication.primaryScreen()
    if screen is None:
        return False
    g = screen.availableGeometry()
    return g.width() <= 1366 or g.height() <= 800


def fit_to_screen(widget, width: int, height: int):
    """Resize to the wanted size, but never larger than the usable screen."""
    screen = QtGui.QGuiApplication.primaryScreen()
    if screen is not None:
        g = screen.availableGeometry()
        width = min(width, max(320, g.width() - 8))
        height = min(height, max(240, g.height() - 8))
    widget.resize(width, height)


class HackerFont:
    @staticmethod
    def mono(size=11, bold=False):
        f = QtGui.QFont("DejaVu Sans Mono", size)
        f.setStyleHint(QtGui.QFont.StyleHint.Monospace)
        f.setBold(bold)
        return f


FX_LEVELS = ("OFF", "SUBTLE", "FULL")


_FX_GAIN = {"OFF": 0.0, "SUBTLE": 0.45, "FULL": 1.0}


_STATE_COLORS = {
    "ESTABLISHED": PHOSPHOR,
    "LISTEN": PHOSPHOR_DIM,
    "TIME_WAIT": PHOSPHOR_DIM,
    "SYN_SENT": AMBER,
    "SYN_RECV": AMBER,
    "FIN_WAIT1": AMBER,
    "FIN_WAIT2": AMBER,
    "LAST_ACK": AMBER,
    "CLOSING": AMBER,
    "CLOSE_WAIT": RED,
}


def state_color(state: str) -> QtGui.QColor:
    """CLOSE_WAIT is red because a pile of them is a socket leak in some
    process; SYN_SENT is amber because a pile of those is something failing to
    connect. Everything ordinary stays phosphor."""
    return _STATE_COLORS.get((state or "").upper(), PHOSPHOR_DIM)


def tray_icon(alert: bool = False) -> QtGui.QIcon:
    """The tray image, with a red pip when something is flagged.

    Falls back to a drawn disc when the packaged icon is not on disk, so a
    source checkout gets a tray icon rather than an invisible one."""
    path = resource_path("icon.png", "icon.ico")
    pix = QtGui.QPixmap(path) if path else QtGui.QPixmap()
    if pix.isNull():
        pix = QtGui.QPixmap(32, 32)
        pix.fill(Qt.GlobalColor.transparent)
        p = QtGui.QPainter(pix)
        p.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing, True)
        p.setPen(QtGui.QPen(PHOSPHOR, 2))
        p.setBrush(QtGui.QBrush(BG))
        p.drawEllipse(3, 3, 26, 26)
        p.end()
    else:
        pix = pix.scaled(32, 32, Qt.AspectRatioMode.KeepAspectRatio,
                         Qt.TransformationMode.SmoothTransformation)
    if alert:
        p = QtGui.QPainter(pix)
        p.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing, True)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QtGui.QBrush(RED))
        p.drawEllipse(pix.width() - 13, pix.height() - 13, 12, 12)
        p.end()
    return QtGui.QIcon(pix)


def _hacker_button(text: str, checkable: bool = False) -> QtWidgets.QPushButton:
    b = QtWidgets.QPushButton(text)
    b.setFont(HackerFont.mono(9 if is_compact() else 10))
    b.setCheckable(checkable)
    b.setStyleSheet((
        "QPushButton { background:#07100a; color:#00ff66; border:1px solid #0b2a12; padding:%s; }"
        "QPushButton:hover { border:1px solid #00ff66; }"
        "QPushButton:checked { background:#0b2a12; border:1px solid #00ff66; }"
    ) % ("3px 6px" if is_compact() else "6px 10px"))
    return b
