"""EventLog: timestamped events and alerts kept in memory (thread-safe).

Extension point: a later "logging" block writes these to disk by polling
``EventLog.since(index)`` from its own worker; nothing here should change.
"""

from __future__ import annotations

import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Literal

Level = Literal["info", "warn", "alert"]


@dataclass(frozen=True)
class Event:
    time: float          # wall clock (time.time())
    level: Level
    source: str
    text: str
    index: int           # monotonically increasing, survives trimming

    def format(self) -> str:
        stamp = time.strftime("%H:%M:%S", time.localtime(self.time))
        ms = int((self.time % 1) * 1000)
        return f"{stamp}.{ms:03d} {self.level.upper():5} {self.source:<8} {self.text}"


@dataclass(frozen=True)
class Alert:
    """A short status shown as a chip in the status strip."""

    text: str
    level: Literal["warn", "alert"] = "warn"


class EventLog:
    def __init__(self, maxlen: int = 5000) -> None:
        self._lock = threading.Lock()
        self._events: deque[Event] = deque(maxlen=maxlen)
        self._next = 0

    def add(self, level: Level, source: str, text: str) -> Event:
        with self._lock:
            ev = Event(time.time(), level, source, text, self._next)
            self._next += 1
            self._events.append(ev)
            return ev

    def info(self, source: str, text: str) -> Event:
        return self.add("info", source, text)

    def warn(self, source: str, text: str) -> Event:
        return self.add("warn", source, text)

    def alert(self, source: str, text: str) -> Event:
        return self.add("alert", source, text)

    def tail(self, n: int) -> list[Event]:
        with self._lock:
            return list(self._events)[-n:]

    def since(self, index: int) -> list[Event]:
        """Events with ``event.index >= index`` (still in memory)."""
        with self._lock:
            return [e for e in self._events if e.index >= index]

    @property
    def next_index(self) -> int:
        with self._lock:
            return self._next

    def __len__(self) -> int:
        with self._lock:
            return len(self._events)
