"""Safety monitor logic: freshness of the input data and the critical distance (FR-12, 8.5).

Events are edge-triggered: one event when a condition appears, one when it clears.
"""

from dataclasses import dataclass
from typing import List, Mapping, Optional, Tuple

from .mission_messages import Event
from .watchdog import DataFreshnessWatchdog


@dataclass(frozen=True)
class SafetyStatus:
    """Periodic summary for the mission manager and the logger."""

    stale_sources: Tuple[str, ...]
    min_obstacle_distance: Optional[float]

    def to_event(self, now: float) -> Event:
        """Status as an event message."""
        return Event('safety_status', now, {'stale_sources': list(self.stale_sources),
                                            'min_obstacle_distance':
                                            self.min_obstacle_distance})


class SafetyMonitorLogic:
    """Watches the data sources and the nearest LiDAR return."""

    def __init__(self, max_age: Mapping[str, float], critical_distance: float) -> None:
        self.watchdog = DataFreshnessWatchdog(max_age)
        self.critical_distance = critical_distance
        self._stale: Tuple[str, ...] = ()
        self._critical = False
        self._started = False

    def mark_received(self, source: str, now: float) -> None:
        """A message (or a TF lookup) from source arrived."""
        self.watchdog.mark_received(source, now)

    def evaluate(self, now: float, min_distance: Optional[float],
                 airborne: bool) -> Tuple[SafetyStatus, List[Event]]:
        """Status plus the events of conditions that changed since the previous call."""
        events: List[Event] = []
        stale = tuple(self.watchdog.stale_sources(now))
        if self._started and stale != self._stale:
            if stale:
                events.append(Event('data_lost', now, {'sources': list(stale)}))
            else:
                events.append(Event('data_restored', now, {}))
        self._started = self._started or not stale
        self._stale = stale
        critical = (airborne and min_distance is not None
                    and min_distance < self.critical_distance)
        if critical and not self._critical:
            events.append(Event('critical_distance', now, {'distance': min_distance}))
        elif self._critical and not critical:
            events.append(Event('critical_distance_cleared', now, {}))
        self._critical = critical
        return SafetyStatus(stale, min_distance), events
