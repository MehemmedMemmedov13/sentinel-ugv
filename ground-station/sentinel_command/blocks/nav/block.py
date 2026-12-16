"""Nav block (live): GPS position, compass heading, home and return-home.

Sources (NAV_SOURCE, Settings page): "vehicle" (telemetry; default),
"serial:<port>[@baud]" (nav_bench over USB), "replay:<path>" (recorded log).

SAFETY: this block sends exactly two things, both through ``ctx.commands``,
both only on a click, both confirmed:
  * Set home     -> flags bit1 (vehicle source; serial/replay set a *local* home, nothing sent)
  * Return home  -> mode 2, enabled only with a good fix, sats >= RTH_MIN_SATS,
                    HDOP <= RTH_MAX_HDOP, a valid calibrated compass and a home
It never sends left/right drive values and never touches core/safety.py.
Return-home itself runs on the vehicle; the app requests it and shows its state.

Extension points: another receiver -> ``sources.py``; map background tiles ->
``map_view.py``; more nav alerts -> ``model.py``.
"""

from __future__ import annotations

from collections.abc import Callable
from pathlib import Path
from typing import Any

from PySide6.QtCore import QObject, QSettings, Qt, Slot
from PySide6.QtWidgets import (QCheckBox, QHBoxLayout, QLabel, QMessageBox, QPushButton, QVBoxLayout,
                               QWidget)

from sentinel_command import settings
from sentinel_command.blocks.base import Block, BlockContext
from sentinel_command.blocks.nav.map_view import MapData, NavMapView
from sentinel_command.blocks.nav.model import NavModel, fix_label
from sentinel_command.blocks.nav.recorder import NavRecorder
from sentinel_command.blocks.nav.sources import NavSample, NavSource, SourceError, VehicleNavSource, make_source
from sentinel_command.core import geo
from sentinel_command.core import protocol as p
from sentinel_command.core.events import Alert
from sentinel_command.core.state import VehicleState

Confirm = Callable[[str, str], bool]
PROJECT_ROOT = Path(__file__).resolve().parents[3]


def _ask(title: str, text: str) -> bool:
    answer = QMessageBox.question(None, title, text,
                                  QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                                  QMessageBox.StandardButton.No)
    return answer == QMessageBox.StandardButton.Yes


def source_kind(spec: str) -> str:
    return spec.strip().partition(":")[0].lower() or "vehicle"


class _UiReceiver(QObject):
    """Lives on the UI thread: worker signals arrive as queued calls."""

    def __init__(self, block: NavBlock) -> None:
        super().__init__()
        self.block = block

    @Slot(object)
    def on_sample(self, s: NavSample) -> None:
        if self.block.stopped:
            return                                   # delivered after stop(): drop it
        self.block._take_sample(s)
        if self.block.worker is not None:
            self.block.worker.consumed()

    @Slot(dict)
    def on_status(self, st: dict) -> None:
        if self.block.stopped:
            return
        if st.get("state") == "lost":
            self.block.model.set_lost(st.get("error", ""))
        else:
            self.block.model.source_lost = False


class NavBlock(Block):
    key = "nav"
    title = "GPS, navigation"
    status = "live"
    live_slot = "bottom_right"

    def __init__(self, confirm: Confirm | None = None) -> None:
        """``confirm(title, text) -> bool`` asks the operator; tests pass a stub."""
        super().__init__()
        self.confirm = confirm or _ask
        self.model = NavModel("vehicle")
        self.source_spec = settings.NAV_SOURCE
        self.source: NavSource | None = None
        self.worker: Any = None
        self.recorder: NavRecorder | None = None
        self.view: NavMapView | None = None
        self._receiver: _UiReceiver | None = None
        self.status_label: QLabel | None = None
        self.source_label: QLabel | None = None
        self.rth_label: QLabel | None = None
        self.reason_label: QLabel | None = None
        self.home_btn: QPushButton | None = None
        self.rth_btn: QPushButton | None = None
        self.heading_up_box: QCheckBox | None = None
        self.stopped = False

    # --- lifecycle ----------------------------------------------------------------------
    def start(self, ctx: BlockContext) -> None:
        super().start(ctx)
        q = QSettings()
        self._receiver = _UiReceiver(self)
        lh = str(q.value("nav/local_home", "") or "")
        if "," in lh:
            try:
                a, b = (float(x) for x in lh.split(","))
                self.model.local_home = (a, b)
            except ValueError:
                pass
        self._open_source(str(q.value("nav/source", settings.NAV_SOURCE)))

    def stop(self) -> None:
        self.stopped = True
        self._close_source()

    def set_source(self, spec: str) -> None:
        """Settings page "Apply": save and switch without restarting the app."""
        spec = spec.strip()
        QSettings().setValue("nav/source", spec)
        self._log("info", f"nav source set to {spec}")
        self._open_source(spec)

    def _open_source(self, spec: str) -> None:
        from sentinel_command.blocks.nav.worker import NavWorker

        self._close_source()
        self.source_spec = spec
        kind = source_kind(spec)
        self.model.reset(kind)
        if self.source_label is not None:
            self.source_label.setText(f"Source: {spec}")
        if kind != "replay":                         # a replay is not recorded again
            log_dir = Path(settings.NAV_LOG_DIR)
            log_dir = log_dir if log_dir.is_absolute() else PROJECT_ROOT / log_dir
            self.recorder = NavRecorder(log_dir, raw=kind == "serial")
        assert self.ctx is not None
        try:
            src = make_source(spec, self.ctx.store,
                              on_raw=self.recorder.raw_line if self.recorder else None)
        except SourceError as e:
            self._log("alert", f"nav source error: {e}")
            self.model.set_lost(str(e))
            return
        self.source = src
        if isinstance(src, VehicleNavSource):
            src.open()                               # polled in on_state, no thread
        else:
            self.worker = NavWorker(src, self._log)
            assert self._receiver is not None
            self.worker.sample_ready.connect(self._receiver.on_sample, Qt.ConnectionType.QueuedConnection)
            self.worker.status.connect(self._receiver.on_status, Qt.ConnectionType.QueuedConnection)
            self.worker.start()

    def _close_source(self) -> None:
        if self.worker is not None:
            self.worker.stop()
            self.worker = None
        elif self.source is not None:
            self.source.close()
        self.source = None
        if self.recorder is not None:
            self.recorder.close()
            self.recorder = None

    def _log(self, level: str, text: str) -> None:
        if self.ctx is not None:
            self.ctx.events.add(level, "nav", text)

    # --- data ------------------------------------------------------------------------------
    def _take_sample(self, s: NavSample) -> None:
        self.model.update(s)
        if self.recorder is not None:
            self.recorder.row(s)

    def on_state(self, state: VehicleState) -> None:
        if isinstance(self.source, VehicleNavSource):
            s = self.source.read()
            if s is not None:
                self._take_sample(s)
        raised, cleared = self.model.changes()
        for a in raised:
            self._log("alert" if a.level == "alert" else "warn", a.text)
        for a in cleared:
            self._log("info", f"cleared: {a.text}")
        self._refresh()

    def map_data(self) -> MapData:
        m = self.model
        s = m.sample
        ref = m.home or (m.trail[0] if m.trail else None)
        pos = m.position()
        robot = geo.enu_offset(*ref, *pos) if ref and pos else None
        trail = [geo.enu_offset(*ref, *t) for t in m.trail] if ref else []
        fix = "No nav data" if s is None else (
            f"fix {fix_label(s)} · {s.sats} sats" if s.has_fix else "No fix")
        return MapData(robot=robot, heading_deg=s.heading_deg if s else None, accuracy_m=m.accuracy_m(),
                       trail=trail, home_set=m.home is not None, home_label=m.home_label,
                       home_dist_bearing=m.home_vector(), simulated=bool(s and s.simulated),
                       fix_text=fix, rth_state=s.rth_state if s else "idle")

    def _refresh(self) -> None:
        import shiboken6

        if self.stopped or (self.view is not None and not shiboken6.isValid(self.view)):
            return
        if self.view is not None:
            self.view.set_data(self.map_data())
        if self.status_label is not None:
            self.status_label.setText(self.model.status_line())
        s = self.model.sample
        ready, why = self.model.rth_ready()
        has_control = bool(self.ctx and self.ctx.commands.has_control)
        if ready and self.model.vehicle_source and not has_control:
            ready, why = False, "viewing only, press Take control first"
        if self.rth_btn is not None:
            self.rth_btn.setEnabled(ready)
        if self.reason_label is not None:
            self.reason_label.setText("" if ready else f"Return home unavailable: {why}")
        if self.rth_label is not None:
            state = s.rth_state if s and self.model.vehicle_source else "-"
            self.rth_label.setText(f"Return home: {state}")
        if self.home_btn is not None:
            self.home_btn.setText("Set home" if self.model.vehicle_source else "Set local home")
            self.home_btn.setEnabled(self.model.fix_ok() and (has_control or not self.model.vehicle_source))

    # --- widgets ----------------------------------------------------------------------------
    def live_panel(self, parent: QWidget) -> QWidget:
        self.view = NavMapView(parent)
        return self.view

    def controls(self, parent: QWidget) -> QWidget:
        w = QWidget(parent)
        lay = QVBoxLayout(w)
        lay.setContentsMargins(4, 2, 4, 2)
        self.status_label = QLabel("no nav data", w)
        self.status_label.setObjectName("mono")
        self.source_label = QLabel(f"Source: {self.source_spec}", w)
        row = QHBoxLayout()
        self.home_btn = QPushButton("Set home", w)
        self.home_btn.clicked.connect(self.on_set_home)
        self.rth_btn = QPushButton("Return home", w)
        self.rth_btn.clicked.connect(self.on_return_home)
        self.rth_btn.setEnabled(False)
        self.heading_up_box = QCheckBox("Heading-up map", w)
        self.heading_up_box.toggled.connect(lambda on: self.view and self.view.set_heading_up(on))
        for b in (self.home_btn, self.rth_btn, self.heading_up_box):
            b.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            row.addWidget(b)
        row.addStretch(1)
        self.rth_label = QLabel("Return home: -", w)
        self.reason_label = QLabel("", w)
        self.reason_label.setObjectName("hint")
        for lab in (self.status_label, self.source_label, self.reason_label):
            lab.setWordWrap(True)                     # long status lines wrap instead of widening the window
        for x in (self.status_label, self.source_label):
            lay.addWidget(x)
        lay.addLayout(row)
        lay.addWidget(self.rth_label)
        lay.addWidget(self.reason_label)
        self._refresh()
        return w

    # --- the only two commands (click + confirm) ----------------------------------------------
    def on_set_home(self) -> None:
        m = self.model
        if not m.fix_ok():
            self._log("warn", "Set home ignored: no fix")
            return
        if m.vehicle_source:
            if m.home is not None and not self.confirm(
                    "Set home", "A home is already set. Replace it with the current position?"):
                return
            assert self.ctx is not None
            self.ctx.commands.set_home()             # flags bit1; vehicle averages its last fixes
            return
        avg = m.averaged_fix()
        if avg is None:
            return
        if m.local_home is not None and not self.confirm(
                "Set local home", "A local home is already set. Replace it?"):
            return
        m.local_home = avg
        QSettings().setValue("nav/local_home", f"{avg[0]:.8f},{avg[1]:.8f}")
        self._log("info", f"local home set to {avg[0]:.7f}, {avg[1]:.7f} (not sent to the vehicle)")

    def on_return_home(self) -> None:
        ready, why = self.model.rth_ready()
        if ready and not (self.ctx and self.ctx.commands.has_control):
            ready, why = False, "viewing only, press Take control first"
        if not ready:
            self._log("warn", f"Return home not available: {why}")
            return
        hv = self.model.home_vector()
        where = f" ({hv[0]:.1f} m @ {hv[1]:.0f}°)" if hv else ""
        if not self.confirm("Return home", f"Drive back to home{where}?\n"
                            "The vehicle drives itself; Space / All stop stops it."):
            return
        assert self.ctx is not None
        self.ctx.commands.set_mode(p.Mode.RETURN_HOME)

    # --- alerts ---------------------------------------------------------------------------------
    def alerts(self, state: VehicleState) -> list[Alert]:
        return [Alert(a.text, "alert" if a.level == "alert" else "warn") for a in self.model.alerts()]
