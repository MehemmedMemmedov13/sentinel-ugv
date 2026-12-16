"""Session nav log: ``logs/nav/<date_time>.csv`` (+ raw ``.nmea`` for serial sources).

CSV columns: t, lat, lon, fix, sats, hdop, heading, flags, rth_state, home_lat, home_lon
(t = seconds since the first sample; flags = ICD nav_flags bits). These files feed
``replay:``. Thread-safe: the worker thread writes raw lines, the UI thread rows.
Files are opened lazily on the first write, so an idle source leaves no empty files.
"""

from __future__ import annotations

import csv
import threading
import time
from pathlib import Path
from typing import IO, Any

from sentinel_command.blocks.nav.sources import NavSample

COLUMNS = ["t", "lat", "lon", "fix", "sats", "hdop", "heading", "flags", "rth_state", "home_lat", "home_lon"]


def _fmt(v: float | None, digits: int) -> str:
    return "" if v is None else f"{v:.{digits}f}"


class NavRecorder:
    def __init__(self, log_dir: Path, raw: bool = False, stamp: str | None = None) -> None:
        self.dir = Path(log_dir)
        self.stamp = stamp or time.strftime("%Y%m%d_%H%M%S")
        self.raw = raw
        self.csv_path = self.dir / f"{self.stamp}.csv"
        self.nmea_path = self.dir / f"{self.stamp}.nmea"
        self._lock = threading.Lock()
        self._csv_fh: IO[str] | None = None
        self._writer: Any = None
        self._nmea_fh: IO[str] | None = None
        self._t0: float | None = None
        self._last_flush = 0.0
        self.rows = 0
        self.error = ""

    def _open_csv(self) -> None:
        self.dir.mkdir(parents=True, exist_ok=True)
        self._csv_fh = self.csv_path.open("w", newline="", encoding="utf-8")
        self._writer = csv.writer(self._csv_fh)
        self._writer.writerow(COLUMNS)

    def row(self, s: NavSample) -> None:
        with self._lock:
            try:
                if self._writer is None:
                    self._open_csv()
                if self._t0 is None:
                    self._t0 = s.t
                home = s.home or (None, None)
                self._writer.writerow([
                    f"{s.t - self._t0:.3f}", _fmt(s.lat, 8), _fmt(s.lon, 8), s.fix, s.sats,
                    _fmt(s.hdop, 1), _fmt(s.heading_deg, 1), s.nav_flags(), s.rth_state,
                    _fmt(home[0], 8), _fmt(home[1], 8)])
                self.rows += 1
                self._maybe_flush()
            except OSError as e:
                self.error = str(e)

    def raw_line(self, line: str) -> None:
        if not self.raw:
            return
        with self._lock:
            try:
                if self._nmea_fh is None:
                    self.dir.mkdir(parents=True, exist_ok=True)
                    self._nmea_fh = self.nmea_path.open("w", encoding="ascii", errors="replace")
                self._nmea_fh.write(line + "\n")
                self._maybe_flush()
            except OSError as e:
                self.error = str(e)

    def _maybe_flush(self) -> None:
        now = time.monotonic()
        if now - self._last_flush > 1.0:
            self._last_flush = now
            for fh in (self._csv_fh, self._nmea_fh):
                if fh is not None:
                    fh.flush()

    def close(self) -> None:
        with self._lock:
            for fh in (self._csv_fh, self._nmea_fh):
                if fh is not None:
                    fh.close()
            self._csv_fh = self._nmea_fh = self._writer = None
