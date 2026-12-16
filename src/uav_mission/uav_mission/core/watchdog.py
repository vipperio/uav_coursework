"""Timeouts: freshness of input data and duration of mission stages (FR-12, 8.5)."""

from typing import Dict, List, Mapping, Optional


def _validate_limits(limits: Mapping[str, float]) -> Dict[str, float]:
    for name, limit in limits.items():
        if limit <= 0.0:
            raise ValueError(f'Timeout for {name} must be positive')
    return dict(limits)


class DataFreshnessWatchdog:
    """Tracks when each data source (odometry, scan, map, TF...) last delivered data."""

    def __init__(self, max_age: Mapping[str, float]) -> None:
        self.max_age = _validate_limits(max_age)
        self._last_seen: Dict[str, Optional[float]] = {name: None for name in self.max_age}

    def mark_received(self, source: str, now: float) -> None:
        """Record a message from source."""
        if source not in self.max_age:
            raise KeyError(f'Unknown data source: {source}')
        self._last_seen[source] = now

    def age(self, source: str, now: float) -> Optional[float]:
        """Seconds since the last message, or None if nothing arrived yet."""
        last = self._last_seen[source]
        return None if last is None else now - last

    def stale_sources(self, now: float) -> List[str]:
        """Sources never received or older than their limit."""
        stale = []
        for source, limit in self.max_age.items():
            age = self.age(source, now)
            if age is None or age > limit:
                stale.append(source)
        return stale

    def is_healthy(self, now: float) -> bool:
        """True when every source is fresh."""
        return not self.stale_sources(now)


class StageTimer:
    """Deadlines for running stages (takeoff, leg, mission, replan, landing)."""

    def __init__(self, timeouts: Mapping[str, float]) -> None:
        self.timeouts = _validate_limits(timeouts)
        self._started: Dict[str, float] = {}

    def start(self, stage: str, now: float) -> None:
        """Start (or restart) the deadline of stage."""
        if stage not in self.timeouts:
            raise KeyError(f'Unknown stage: {stage}')
        self._started[stage] = now

    def stop(self, stage: str) -> None:
        """Stop watching stage; unknown or idle stages are ignored."""
        self._started.pop(stage, None)

    def is_running(self, stage: str) -> bool:
        """True if stage has been started and not stopped."""
        return stage in self._started

    def elapsed(self, stage: str, now: float) -> Optional[float]:
        """Seconds since stage started, or None when idle."""
        started = self._started.get(stage)
        return None if started is None else now - started

    def expired_stages(self, now: float) -> List[str]:
        """Running stages whose deadline has passed."""
        return [stage for stage, started in self._started.items()
                if now - started > self.timeouts[stage]]
