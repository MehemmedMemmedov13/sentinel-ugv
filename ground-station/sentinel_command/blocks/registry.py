"""Ordered list of blocks the app loads.

Extension point: add a new block here (one line). Order = order of sidebar
pages and controls-window sections.
"""

from __future__ import annotations

from sentinel_command.blocks.base import Block
from sentinel_command.blocks.battery.block import BatteryBlock
from sentinel_command.blocks.camera.block import CameraBlock
from sentinel_command.blocks.door.block import DoorBlock
from sentinel_command.blocks.nav.block import NavBlock
from sentinel_command.blocks.scope.block import ScopeBlock


def load_blocks() -> list[Block]:
    return [
        DoorBlock(),       # live: door command + state
        BatteryBlock(),    # live: reads telemetry
        CameraBlock(),     # planned: video + YOLO
        ScopeBlock(),      # planned: radar + sonar + lidar
        NavBlock(),        # planned: GPS + compass
    ]
