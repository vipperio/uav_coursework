"""Retry and timeout policy for asynchronous service calls to ArduPilot (8.5).

Time is passed in by the caller (simulation time in the nodes), so the policy is the same
whether the simulator runs faster or slower than real time.
"""

from dataclasses import dataclass
from enum import Enum
from typing import Optional


@dataclass(frozen=True)
class RetrySettings:
    """Attempts, time to wait for one response and pause between attempts (s)."""

    max_attempts: int
    call_timeout: float
    retry_delay: float

    def __post_init__(self) -> None:
        if self.max_attempts < 1:
            raise ValueError('max_attempts must be at least 1')
        if self.call_timeout <= 0.0:
            raise ValueError('call_timeout must be positive')
        if self.retry_delay < 0.0:
            raise ValueError('retry_delay must not be negative')


class CallDecision(Enum):
    """What the caller should do now."""

    CALL = 'call'            # send a request now
    WAIT = 'wait'            # a request is pending or the retry pause is running
    SUCCEEDED = 'succeeded'  # a request succeeded
    FAILED = 'failed'        # all attempts failed or timed out


class ServiceCallRetry:
    """Tracks one logical request (e.g. "switch to GUIDED") across several attempts."""

    def __init__(self, settings: RetrySettings) -> None:
        self.settings = settings
        self.attempts = 0
        self.last_failure = ''
        self._pending_since: Optional[float] = None
        self._retry_after: Optional[float] = None
        self._succeeded = False

    def reset(self) -> None:
        """Forget previous attempts (a new logical request)."""
        self.__init__(self.settings)

    def next_action(self, now: float) -> CallDecision:
        """Decide whether to send a request; a pending call past call_timeout fails."""
        if self._succeeded:
            return CallDecision.SUCCEEDED
        if self._pending_since is not None:
            if now - self._pending_since < self.settings.call_timeout:
                return CallDecision.WAIT
            self._register_failure(now, 'no response within the call timeout')
        if self.attempts >= self.settings.max_attempts:
            return CallDecision.FAILED
        if self._retry_after is not None and now < self._retry_after:
            return CallDecision.WAIT
        return CallDecision.CALL

    def mark_called(self, now: float) -> None:
        """A request has been sent."""
        self.attempts += 1
        self._pending_since = now

    def mark_result(self, success: bool, now: float, detail: str = '') -> None:
        """The response arrived; responses to a timed-out request are ignored."""
        if self._pending_since is None:
            return
        if success:
            self._pending_since = None
            self._succeeded = True
        else:
            self._register_failure(now, detail or 'request rejected')

    def _register_failure(self, now: float, reason: str) -> None:
        self._pending_since = None
        self._retry_after = now + self.settings.retry_delay
        self.last_failure = reason
