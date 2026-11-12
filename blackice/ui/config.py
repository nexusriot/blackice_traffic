"""Opt-in persisted UI state (QSettings)."""
from typing import Optional

from PyQt6 import QtCore



CONFIG_ORG = "blackice"


CONFIG_APP = "blackice_traffic"


def app_settings() -> QtCore.QSettings:
    """A predictable, hand-editable INI store (~/.config/blackice/blackice_traffic.ini)
    that behaves the same for the source tree, the PyInstaller binary and the .deb."""
    return QtCore.QSettings(
        QtCore.QSettings.Format.IniFormat,
        QtCore.QSettings.Scope.UserScope,
        CONFIG_ORG,
        CONFIG_APP,
    )


class AppConfig:
    """Opt-in persistence of window geometry, layout and view state.

    Only the enabled flag is always written; every other key is read and
    written exclusively while saving is on, so switching it off leaves the app
    starting from defaults again. Reads never raise: the INI is meant to be
    hand-editable, and a mangled value must not stop the app from starting."""

    KEY_ENABLED = "config/save_enabled"

    def __init__(self, settings: Optional[QtCore.QSettings] = None):
        self._s = settings if settings is not None else app_settings()
        self._enabled = self._read(self.KEY_ENABLED, False, bool)

    @property
    def enabled(self) -> bool:
        return self._enabled

    @property
    def path(self) -> str:
        return self._s.fileName()

    def _read(self, key: str, default, cast=None):
        try:
            if cast is not None:
                return self._s.value(key, default, type=cast)
            return self._s.value(key, default)
        except (TypeError, ValueError):
            return default

    def set_enabled(self, on: bool):
        self._enabled = bool(on)
        self._s.setValue(self.KEY_ENABLED, self._enabled)
        self._s.sync()

    def get(self, key: str, default=None, cast=None):
        if not self._enabled:
            return default
        return self._read(key, default, cast)

    def set(self, key: str, value):
        if not self._enabled:
            return
        self._s.setValue(key, value)

    def clear_state(self):
        """Forget every saved layout key, keeping the enabled flag itself."""
        for key in self._s.allKeys():
            if key != self.KEY_ENABLED:
                self._s.remove(key)
        self._s.sync()

    def sync(self):
        self._s.sync()
