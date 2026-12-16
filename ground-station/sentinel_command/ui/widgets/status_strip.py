"""Status strip across the top of the monitor window."""

from __future__ import annotations

from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import QHBoxLayout, QLabel, QPushButton, QWidget

from sentinel_command.blocks.door.block import door_text
from sentinel_command.core import protocol as p
from sentinel_command.core.commands import MODE_NAMES
from sentinel_command.core.events import Alert
from sentinel_command.core.state import VehicleState

LINK_GREEN_S = 0.5

# fault bits that become chips here (battery chips come from the battery block)
FAULT_CHIPS = {
    p.FAULT_OBSTACLE: Alert("Obstacle ahead", "alert"),
    p.FAULT_SPEED_LIMITED: Alert("Speed limited", "warn"),
    p.FAULT_LINK_TIMEOUT: Alert("Vehicle failsafe", "alert"),
}


def vehicle_alerts(state: VehicleState) -> list[Alert]:
    if not state.link_ok:
        return [Alert("Link lost" if state.has_telemetry else "No link", "alert")]
    return [a for bit, a in FAULT_CHIPS.items() if state.fault_flags & bit]


class StatusStrip(QWidget):
    all_stop_clicked = Signal()
    controls_clicked = Signal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("statusStrip")
        self.setFixedHeight(32)
        self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        lay = QHBoxLayout(self)
        lay.setContentsMargins(8, 2, 6, 2)
        lay.setSpacing(14)
        name = QLabel("SENTINEL COMMAND", self)
        name.setObjectName("appName")
        self.link = QLabel("No link", self)
        self.link.setObjectName("linkBad")
        self.mode = QLabel("Mode: -", self)
        self.battery = QLabel("Battery: -", self)
        self.door = QLabel("Door: -", self)
        for w in (name, self.link, self.mode, self.battery, self.door):
            lay.addWidget(w)
        self.chips_box = QHBoxLayout()
        self.chips_box.setSpacing(4)
        lay.addLayout(self.chips_box)
        lay.addStretch(1)
        ctl = QPushButton("Controls", self)
        ctl.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        ctl.clicked.connect(self.controls_clicked)
        stop = QPushButton("All stop", self)
        stop.setObjectName("allStopSmall")
        stop.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        stop.clicked.connect(self.all_stop_clicked)
        lay.addWidget(ctl)
        lay.addWidget(stop)
        self._chips: list[Alert] = []
        self._bad: bool | None = None

    def update_state(self, state: VehicleState, alerts: list[Alert]) -> None:
        good = state.link_ok and state.link_age_s < LINK_GREEN_S
        if good:
            self.link.setText(f"Link OK {state.link_age_s * 1000:4.0f} ms")
        else:
            self.link.setText("Link lost" if state.has_telemetry else "No link")
        if self._bad is None or self._bad == good:
            self._bad = not good
            self.link.setObjectName("linkOk" if good else "linkBad")
            self.setProperty("bad", not good)
            for w in (self, self.link):
                w.style().unpolish(w)
                w.style().polish(w)
        if state.has_telemetry:
            self.mode.setText(f"Mode: {MODE_NAMES.get(state.mode, state.mode)}")
            self.battery.setText(f"Battery: {state.battery_v:.2f} V")
        self.door.setText(f"Door: {door_text(state)}")
        if alerts != self._chips:
            self._set_chips(alerts)

    def _set_chips(self, alerts: list[Alert]) -> None:
        self._chips = list(alerts)
        while self.chips_box.count():
            item = self.chips_box.takeAt(0)
            if item.widget():
                item.widget().deleteLater()
        for a in alerts:
            chip = QLabel(a.text, self)
            chip.setObjectName("chipAlert" if a.level == "alert" else "chipWarn")
            self.chips_box.addWidget(chip)

    @property
    def chip_texts(self) -> list[str]:
        return [a.text for a in self._chips]
