"""Map page (placeholder).

Plug in later: an offline tile map (or a floor plan of the room) with the
vehicle track, home and waypoints, fed from ``VehicleState`` lat/lon/heading.
Give the replacement widget an ``on_state(state)`` method; the monitor window
calls it on every page that has one.
"""

from __future__ import annotations

from PySide6.QtWidgets import QWidget

from sentinel_command.ui.widgets.placeholder import PlaceholderPanel


class MapPage(PlaceholderPanel):
    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__("Map", detail="Vehicle track, home and waypoints will be drawn here "
                                       "once GPS and compass are connected.", parent=parent)
