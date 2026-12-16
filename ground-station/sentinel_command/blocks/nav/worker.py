"""Qt bridge for nav sources that need a thread (serial, replay).

A worker thread opens the source (retrying with back-off 0.5 -> 1 -> 2 s),
polls ``read()`` at NAV_POLL_HZ and hands only the newest sample to the UI
through a signal; at most one sample is in flight (no queue). The vehicle
source needs no thread: the block polls it in ``on_state``.
"""

from __future__ import annotations

import threading
from collections.abc import Callable

from PySide6.QtCore import QObject, Signal

from sentinel_command import settings
from sentinel_command.blocks.nav.sources import NavSample, NavSource, SourceError

Log = Callable[[str, str], None]


class NavWorker(QObject):
    sample_ready = Signal(object)      # NavSample
    status = Signal(dict)              # {"state": "live" | "lost", "error": str, "source": str}

    def __init__(self, source: NavSource, log: Log, parent: QObject | None = None) -> None:
        super().__init__(parent)
        self.source = source
        self.log = log
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._lock = threading.Lock()
        self._waiting: NavSample | None = None
        self._in_flight = False

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, name="nav-worker", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        self.source.close()

    def consumed(self) -> None:
        """UI thread: the last sample was handled; send the newest waiting one."""
        with self._lock:
            s, self._waiting = self._waiting, None
            self._in_flight = s is not None
        if s is not None:
            self.sample_ready.emit(s)

    def _emit(self, s: NavSample) -> None:
        with self._lock:
            if self._in_flight:
                self._waiting = s
                return
            self._in_flight = True
        self.sample_ready.emit(s)

    def _run(self) -> None:
        backoff = settings.NAV_BACKOFF_S
        attempt = 0
        is_open = False
        was_lost = False
        period = 1.0 / settings.NAV_POLL_HZ
        name = self.source.name
        while not self._stop.is_set():
            if not is_open:
                try:
                    self.source.open()
                    is_open = True
                    attempt = 0
                    self.log("info", f"nav source {'reconnected' if was_lost else 'opened'}: {name}")
                    self.status.emit({"state": "live", "error": "", "source": name})
                except SourceError as e:
                    if not was_lost:
                        self.log("alert", f"nav source lost: {name} ({e})")
                    was_lost = True
                    self.status.emit({"state": "lost", "error": str(e), "source": name})
                    self._stop.wait(backoff[min(attempt, len(backoff) - 1)])
                    attempt += 1
                    continue
            try:
                s = self.source.read()
            except SourceError as e:
                self.log("alert", f"nav source lost: {name} ({e})")
                was_lost = True
                self.status.emit({"state": "lost", "error": str(e), "source": name})
                self.source.close()
                is_open = False
                continue
            if s is not None:
                self._emit(s)
            self._stop.wait(period)
