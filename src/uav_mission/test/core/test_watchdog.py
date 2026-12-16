import pytest

from uav_mission.core.watchdog import DataFreshnessWatchdog, StageTimer


def test_sources_are_stale_until_received_and_after_timeout():
    watchdog = DataFreshnessWatchdog({'odometry': 1.0, 'map': 5.0})
    assert watchdog.stale_sources(0.0) == ['odometry', 'map']
    assert watchdog.age('odometry', 0.0) is None
    watchdog.mark_received('odometry', 10.0)
    watchdog.mark_received('map', 10.0)
    assert watchdog.is_healthy(11.0)               # exactly at the limit is still fresh
    assert watchdog.age('odometry', 11.0) == 1.0
    assert watchdog.stale_sources(11.5) == ['odometry']
    assert not watchdog.is_healthy(16.0)


def test_unknown_source_and_invalid_limit():
    with pytest.raises(KeyError):
        DataFreshnessWatchdog({'scan': 1.0}).mark_received('gps', 0.0)
    with pytest.raises(ValueError, match='scan'):
        DataFreshnessWatchdog({'scan': 0.0})


def test_stage_timer_lifecycle():
    timer = StageTimer({'takeoff': 30.0, 'mission': 900.0})
    assert timer.expired_stages(1000.0) == []
    assert not timer.is_running('takeoff') and timer.elapsed('takeoff', 5.0) is None
    timer.start('takeoff', 0.0)
    timer.start('mission', 0.0)
    assert timer.is_running('takeoff') and timer.elapsed('takeoff', 12.0) == 12.0
    assert timer.expired_stages(30.0) == []
    assert timer.expired_stages(31.0) == ['takeoff']
    timer.stop('takeoff')
    timer.stop('takeoff')
    assert timer.expired_stages(901.0) == ['mission']
    timer.start('mission', 901.0)
    assert timer.expired_stages(902.0) == []


def test_stage_timer_rejects_unknown_stage():
    with pytest.raises(KeyError):
        StageTimer({'leg': 10.0}).start('orbit', 0.0)
    with pytest.raises(ValueError):
        StageTimer({'leg': -1.0})
