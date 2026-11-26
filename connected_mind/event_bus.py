from __future__ import annotations

from collections import deque
from typing import Any, Callable

from connected_mind.models import CollectiveEvent

EventListener = Callable[[CollectiveEvent], None]


class CollectiveEventBus:
    """In-memory pub/sub neural event bus shared by the entire humanoid fleet."""

    def __init__(self, max_history: int = 250) -> None:
        self._history: deque[CollectiveEvent] = deque(maxlen=max_history)
        self._listeners: list[EventListener] = []
        self._seq: int = 0
        self.total_messages: int = 0

    def subscribe(self, listener: EventListener) -> None:
        self._listeners.append(listener)

    def publish(
        self,
        sim_time: float,
        category: str,
        message: str,
        severity: str = "info",
        metadata: dict[str, Any] | None = None,
    ) -> CollectiveEvent:
        self._seq += 1
        self.total_messages += 1
        event = CollectiveEvent(
            seq=self._seq,
            sim_time=sim_time,
            category=category,
            severity=severity,
            message=message,
            metadata=metadata or {},
        )
        self._history.append(event)
        for listener in self._listeners:
            listener(event)
        return event

    def recent(self, limit: int = 40) -> list[dict[str, Any]]:
        if limit <= 0:
            return []
        items = list(self._history)[-limit:]
        return [ev.to_dict() for ev in reversed(items)]

    def clear(self) -> None:
        self._history.clear()
        self._seq = 0
        self.total_messages = 0
