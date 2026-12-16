import pytest

from uav_mission.core.service_retry import CallDecision, RetrySettings, ServiceCallRetry

SETTINGS = RetrySettings(max_attempts=2, call_timeout=5.0, retry_delay=1.0)


@pytest.mark.parametrize('kwargs', [
    dict(max_attempts=0, call_timeout=1.0, retry_delay=0.0),
    dict(max_attempts=1, call_timeout=0.0, retry_delay=0.0),
    dict(max_attempts=1, call_timeout=1.0, retry_delay=-1.0)])
def test_invalid_settings(kwargs):
    with pytest.raises(ValueError):
        RetrySettings(**kwargs)


def test_first_call_then_wait_then_success():
    retry = ServiceCallRetry(SETTINGS)
    assert retry.next_action(0.0) is CallDecision.CALL
    retry.mark_called(0.0)
    assert retry.next_action(1.0) is CallDecision.WAIT
    retry.mark_result(True, 2.0)
    assert retry.next_action(2.0) is CallDecision.SUCCEEDED
    assert retry.attempts == 1


def test_rejection_retries_after_delay_then_fails():
    retry = ServiceCallRetry(SETTINGS)
    retry.mark_called(0.0)
    retry.mark_result(False, 0.5, 'mode refused')
    assert retry.last_failure == 'mode refused'
    assert retry.next_action(1.0) is CallDecision.WAIT
    assert retry.next_action(1.5) is CallDecision.CALL
    retry.mark_called(1.5)
    retry.mark_result(False, 2.0)
    assert retry.last_failure == 'request rejected'
    assert retry.next_action(10.0) is CallDecision.FAILED


def test_timeout_counts_as_failed_attempt_and_late_answer_is_ignored():
    retry = ServiceCallRetry(SETTINGS)
    retry.mark_called(0.0)
    assert retry.next_action(4.9) is CallDecision.WAIT
    assert retry.next_action(5.0) is CallDecision.WAIT  # timed out, retry pause running
    assert 'timeout' in retry.last_failure
    retry.mark_result(True, 5.5)  # answer to the timed-out request
    assert retry.next_action(6.0) is CallDecision.CALL


def test_reset_starts_a_new_request():
    retry = ServiceCallRetry(SETTINGS)
    retry.mark_called(0.0)
    retry.mark_result(True, 0.1)
    retry.reset()
    assert retry.attempts == 0
    assert retry.next_action(0.2) is CallDecision.CALL
