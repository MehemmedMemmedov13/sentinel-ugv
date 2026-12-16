"""Controls window: the only place commands are issued from.

Dead-man (safety rule 2): drive is non-zero only while W/A/S/D is held AND
this window is active and not minimised. Key release, focus loss or minimising
zeroes drive. Closing the window sends All stop.
"""

from __future__ import annotations

from typing import TYPE_CHECKING

from PySide6.QtCore import QEvent, QSettings, Qt
from PySide6.QtGui import QCloseEvent, QFont
from PySide6.QtWidgets import (QCheckBox, QGridLayout, QGroupBox, QHBoxLayout, QLabel,
                               QPlainTextEdit, QPushButton, QScrollArea, QSlider, QVBoxLayout,
                               QWidget)

from sentinel_command import settings
from sentinel_command.core import protocol as p
from sentinel_command.core.state import VehicleState
from sentinel_command.ui.widgets.placeholder import Tile

if TYPE_CHECKING:
    from sentinel_command.ui.app import SentinelApp

DRIVE_KEYS = {Qt.Key.Key_W: "W", Qt.Key.Key_A: "A", Qt.Key.Key_S: "S", Qt.Key.Key_D: "D"}
TURN_SHARE = 0.5   # how much A/D bends the path while W/S is held


def mix(keys: set[str], speed_pct: int) -> tuple[int, int]:
    """W/A/S/D -> (left, right) in -1000..1000."""
    s = settings.DRIVE_MAX * speed_pct / 100
    fwd = ("W" in keys) - ("S" in keys)
    turn = ("D" in keys) - ("A" in keys)
    if fwd:
        left, right = s * (fwd + TURN_SHARE * turn), s * (fwd - TURN_SHARE * turn)
    else:
        left, right = s * turn, -s * turn
    return p.clamp_drive(round(left)), p.clamp_drive(round(right))


def _nofocus(*widgets: QWidget) -> None:
    for w in widgets:
        w.setFocusPolicy(Qt.FocusPolicy.NoFocus)


class ControlWindow(QWidget):
    def __init__(self, app: SentinelApp) -> None:
        super().__init__(None, Qt.WindowType.Window)
        self.app = app
        self.commands = app.commands
        self.keys: set[str] = set()
        self.log_index = 0
        self.setWindowTitle("Sentinel Controls")
        self.resize(420, 520)

        # 1. header
        title = QLabel("Controls", self)
        title.setObjectName("controlsTitle")
        self.control_state = QLabel("Viewing only", self)
        self.control_state.setObjectName("viewingOnly")
        self.take = QPushButton("Take control", self)
        self.take.clicked.connect(self.commands.take_control)
        self.on_top = QCheckBox("Stay on top", self)
        self.on_top.toggled.connect(self._stay_on_top)
        header = QHBoxLayout()
        header.addWidget(title)
        header.addWidget(self.control_state, 1)
        header.addWidget(self.on_top)
        header.addWidget(self.take)

        # 2. all stop
        self.stop_btn = QPushButton("ALL STOP   (Space)", self)
        self.stop_btn.setObjectName("allStopBig")
        self.stop_btn.setMinimumHeight(54)
        self.stop_btn.clicked.connect(lambda: self.commands.all_stop("controls button"))

        # 3. mode row. Set home and Return home live in the "GPS, navigation"
        # section below: they are gated on fix/compass/home and need confirmation.
        mode_box = QGroupBox("Mode", self)
        ml = QHBoxLayout(mode_box)
        self.mode_buttons: dict[int, QPushButton] = {}
        for text, mode in (("Stop", p.Mode.STOP), ("Manual", p.Mode.MANUAL)):
            b = QPushButton(text, mode_box)
            b.setCheckable(True)
            b.clicked.connect(lambda _=False, m=mode: self.commands.set_mode(m))
            self.mode_buttons[mode] = b
            ml.addWidget(b)
        self.rth_mode = QLabel("", mode_box)
        self.rth_mode.setObjectName("haveControl")
        ml.addWidget(self.rth_mode, 1)

        # 4. drive
        drive_box = QGroupBox("Drive", self)
        dl = QVBoxLayout(drive_box)
        grid = QGridLayout()
        self.key_labels: dict[str, QLabel] = {}
        for k, (r, c) in {"W": (0, 1), "A": (1, 0), "S": (1, 1), "D": (1, 2)}.items():
            lab = QLabel(k, drive_box)
            lab.setObjectName("key")
            lab.setAlignment(Qt.AlignmentFlag.AlignCenter)
            lab.setFixedSize(38, 34)
            self.key_labels[k] = lab
            grid.addWidget(lab, r, c)
        keys_row = QHBoxLayout()
        keys_row.addLayout(grid)
        side = QVBoxLayout()
        self.speed = QSlider(Qt.Orientation.Horizontal, drive_box)
        self.speed.setRange(settings.MIN_SPEED_PCT, 100)
        self.speed.setValue(settings.DEFAULT_SPEED_PCT)
        self.speed_label = QLabel(drive_box)
        self.speed.valueChanged.connect(lambda v: self.speed_label.setText(f"Speed {v} %"))
        self.speed_label.setText(f"Speed {self.speed.value()} %")
        self.drive_label = QLabel("L 0  R 0", drive_box)
        self.drive_label.setObjectName("mono")
        side.addWidget(self.speed_label)
        side.addWidget(self.speed)
        side.addWidget(self.drive_label)
        keys_row.addSpacing(12)
        keys_row.addLayout(side, 1)
        dl.addLayout(keys_row)
        hint = QLabel("Hold to drive, release to stop", drive_box)
        hint.setObjectName("hint")
        dl.addWidget(hint)

        # 5-7. block sections (door first via registry order)
        sections = QWidget(self)
        sl = QVBoxLayout(sections)
        sl.setContentsMargins(0, 0, 0, 0)
        sl.addWidget(mode_box)
        sl.addWidget(drive_box)
        for block in app.blocks:
            w = block.controls(sections)
            if w is not None:
                sl.addWidget(Tile(block.title, w, planned=block.status == "planned"))
        sl.addStretch(1)
        scroll = QScrollArea(self)
        scroll.setWidgetResizable(True)
        scroll.setWidget(sections)
        scroll.setFrameShape(QScrollArea.Shape.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)

        # 8. command log
        self.log = QPlainTextEdit(self)
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(settings.COMMAND_LOG_LINES)
        mono = QFont("Consolas", 8)
        mono.setStyleHint(QFont.StyleHint.Monospace)
        self.log.setFont(mono)
        self.log.setFixedHeight(120)

        lay = QVBoxLayout(self)
        lay.addLayout(header)
        lay.addWidget(self.stop_btn)
        lay.addWidget(scroll, 1)
        lay.addWidget(QLabel("Command log", self))
        lay.addWidget(self.log)

        # Keyboard belongs to the window (dead-man), never to a button.
        for w in self.findChildren(QPushButton) + self.findChildren(QSlider) + \
                self.findChildren(QCheckBox) + [self.log, scroll]:
            _nofocus(w)
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)

        geo = QSettings().value("controls/geometry")
        if geo is not None:
            self.restoreGeometry(geo)

    # --- dead-man -------------------------------------------------------------------
    def has_drive_focus(self) -> bool:
        return self.isVisible() and self.isActiveWindow() and not self.isMinimized()

    def set_key(self, qt_key: int, pressed: bool) -> None:
        k = DRIVE_KEYS.get(qt_key)
        if k is None:
            return
        if pressed and self.has_drive_focus():
            self.keys.add(k)
        else:
            self.keys.discard(k)
        self.update_drive()

    def release_all(self) -> None:
        self.keys.clear()
        self.update_drive()

    def poll_gamepad(self) -> tuple[int, int] | None:
        """Gamepad slot (empty). Return (left, right) in -1000..1000 while the
        gamepad's dead-man trigger is held, else None. Plug QtGamepad / SDL here."""
        return None

    def update_drive(self) -> None:
        """Called on every key change and every UI tick."""
        focused = self.has_drive_focus()
        if not focused:
            self.keys.clear()
        left, right = mix(self.keys, self.speed.value())
        pad = self.poll_gamepad()
        held = bool(self.keys)
        if pad is not None and not held:
            left, right, held = pad[0], pad[1], True
        if not (held and focused):
            left = right = 0
        self.commands.safety.set_deadman(held, focused)
        self.commands.set_drive(left, right)
        self.drive_label.setText(f"L {left:+5d}  R {right:+5d}")
        for k, lab in self.key_labels.items():
            on = k in self.keys
            if lab.property("held") != on:
                lab.setProperty("held", on)
                lab.style().unpolish(lab)
                lab.style().polish(lab)

    def changeEvent(self, event: QEvent) -> None:  # noqa: N802
        if event.type() in (QEvent.Type.ActivationChange, QEvent.Type.WindowStateChange):
            if not self.has_drive_focus():
                self.release_all()
        super().changeEvent(event)

    def focusOutEvent(self, event) -> None:  # noqa: N802
        super().focusOutEvent(event)
        if not self.isActiveWindow():
            self.release_all()

    # --- view -----------------------------------------------------------------------
    def _stay_on_top(self, on: bool) -> None:
        self.setWindowFlag(Qt.WindowType.WindowStaysOnTopHint, on)
        self.show()

    def on_state(self, state: VehicleState) -> None:
        has = self.commands.has_control
        if self.take.isEnabled() == has:
            self.control_state.setText("You have control" if has else "Viewing only")
            self.control_state.setObjectName("haveControl" if has else "viewingOnly")
            self.control_state.style().unpolish(self.control_state)
            self.control_state.style().polish(self.control_state)
            self.take.setEnabled(not has)
        current = self.commands.mode
        for mode, b in self.mode_buttons.items():
            b.setChecked(mode == current)
        self.rth_mode.setText("Return home requested" if current == p.Mode.RETURN_HOME else "")
        new = self.app.events.since(self.log_index)
        if new:
            self.log_index = new[-1].index + 1
            self.log.appendPlainText("\n".join(e.format() for e in new[-settings.COMMAND_LOG_LINES:]))

    def save_geometry(self) -> None:
        QSettings().setValue("controls/geometry", self.saveGeometry())

    def closeEvent(self, event: QCloseEvent) -> None:  # noqa: N802
        self.release_all()
        self.save_geometry()
        if not self.app.shutting_down:
            self.commands.all_stop("controls window closed")
        event.accept()
