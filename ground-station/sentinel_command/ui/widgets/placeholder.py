"""Tiles and placeholders used for blocks and unfinished pages."""

from __future__ import annotations

from PySide6.QtCore import Qt
from PySide6.QtWidgets import QFrame, QHBoxLayout, QLabel, QVBoxLayout, QWidget

NOT_CONNECTED = "Not connected yet"


class Tile(QFrame):
    """A titled frame around a block widget. Planned blocks get a grey
    "Not connected yet" badge; live blocks a green "live" badge."""

    def __init__(self, title: str, body: QWidget | None, planned: bool,
                 parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("tile")
        self.planned = planned
        lay = QVBoxLayout(self)
        lay.setContentsMargins(1, 1, 1, 1)
        lay.setSpacing(0)
        head = QWidget(self)
        head.setObjectName("tileHead")
        hl = QHBoxLayout(head)
        hl.setContentsMargins(8, 3, 8, 3)
        name = QLabel(title, head)
        name.setObjectName("tileTitle")
        badge = QLabel(NOT_CONNECTED if planned else "live", head)
        badge.setObjectName("badgePlanned" if planned else "badgeLive")
        hl.addWidget(name)
        hl.addStretch(1)
        hl.addWidget(badge)
        lay.addWidget(head)
        if body is None:
            body = QLabel(NOT_CONNECTED, self)
            body.setAlignment(Qt.AlignmentFlag.AlignCenter)
            body.setObjectName("placeholderText")
        body.setParent(self)
        lay.addWidget(body, 1)
        self.body = body


class PlaceholderPanel(QWidget):
    """A page or section that exists in the layout but has no content yet."""

    def __init__(self, title: str, text: str = NOT_CONNECTED, detail: str = "",
                 parent: QWidget | None = None) -> None:
        super().__init__(parent)
        lay = QVBoxLayout(self)
        lay.addStretch(1)
        t = QLabel(title, self)
        t.setObjectName("placeholderTitle")
        t.setAlignment(Qt.AlignmentFlag.AlignCenter)
        s = QLabel(text, self)
        s.setObjectName("placeholderText")
        s.setAlignment(Qt.AlignmentFlag.AlignCenter)
        lay.addWidget(t)
        lay.addWidget(s)
        if detail:
            d = QLabel(detail, self)
            d.setObjectName("placeholderDetail")
            d.setAlignment(Qt.AlignmentFlag.AlignCenter)
            d.setWordWrap(True)
            lay.addWidget(d)
        lay.addStretch(2)
