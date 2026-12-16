"""Live page: camera on top (~60 %), scope bottom-left, nav bottom-right.

Built from QSplitters so every pane can be resized by dragging. Each slot is
filled by the block whose ``live_slot`` matches; see ``blocks/registry.py``.
"""

from __future__ import annotations

from PySide6.QtCore import Qt
from PySide6.QtWidgets import QSplitter, QVBoxLayout, QWidget

from sentinel_command.blocks.base import Block
from sentinel_command.ui.widgets.placeholder import Tile

SLOT_TITLES = {"main": "Camera, YOLO", "bottom_left": "Radar, sonar, lidar",
               "bottom_right": "GPS, navigation"}


class LivePage(QWidget):
    def __init__(self, blocks: list[Block], parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.tiles: dict[str, Tile] = {}
        for slot, title in SLOT_TITLES.items():
            block = next((b for b in blocks if b.live_slot == slot), None)
            if block is None:
                self.tiles[slot] = Tile(title, None, planned=True)
            else:
                body = block.live_panel(self)
                self.tiles[slot] = Tile(block.title, body, planned=block.status == "planned")

        self.bottom = QSplitter(Qt.Orientation.Horizontal)
        self.bottom.addWidget(self.tiles["bottom_left"])
        self.bottom.addWidget(self.tiles["bottom_right"])
        self.bottom.setSizes([500, 500])

        self.vertical = QSplitter(Qt.Orientation.Vertical)
        self.vertical.addWidget(self.tiles["main"])
        self.vertical.addWidget(self.bottom)
        self.vertical.setStretchFactor(0, 6)
        self.vertical.setStretchFactor(1, 4)
        self.vertical.setSizes([600, 400])
        for s in (self.bottom, self.vertical):
            s.setChildrenCollapsible(False)
            s.setHandleWidth(6)

        lay = QVBoxLayout(self)
        lay.setContentsMargins(6, 6, 6, 6)
        lay.addWidget(self.vertical)
