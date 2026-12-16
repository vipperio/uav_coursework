from uav_mission.core.safety_logic import SafetyMonitorLogic

LIMITS = {'odometry': 1.0, 'scan': 1.0}


def kinds(events):
    return [event.kind for event in events]


def test_no_loss_events_before_all_sources_were_seen():
    logic = SafetyMonitorLogic(LIMITS, critical_distance=0.5)
    status, events = logic.evaluate(0.0, None, airborne=False)
    assert status.stale_sources == ('odometry', 'scan') and events == []
    logic.mark_received('odometry', 0.5)
    status, events = logic.evaluate(0.6, None, airborne=False)
    assert status.stale_sources == ('scan',) and events == []


def test_loss_and_restoration_are_edge_events():
    logic = SafetyMonitorLogic(LIMITS, critical_distance=0.5)
    logic.mark_received('odometry', 1.0)
    logic.mark_received('scan', 1.0)
    assert logic.evaluate(1.5, 2.0, airborne=True)[1] == []
    status, events = logic.evaluate(2.5, 2.0, airborne=True)
    assert kinds(events) == ['data_lost'] and events[0].data['sources'] == ['odometry', 'scan']
    assert logic.evaluate(2.6, 2.0, airborne=True)[1] == []
    logic.mark_received('odometry', 2.7)
    logic.mark_received('scan', 2.7)
    assert kinds(logic.evaluate(2.8, 2.0, airborne=True)[1]) == ['data_restored']


def test_critical_distance_only_in_flight_and_edge_triggered():
    logic = SafetyMonitorLogic({'scan': 10.0}, critical_distance=0.5)
    logic.mark_received('scan', 0.0)
    assert logic.evaluate(0.1, 0.3, airborne=False)[1] == []
    status, events = logic.evaluate(0.2, 0.3, airborne=True)
    assert kinds(events) == ['critical_distance'] and events[0].data['distance'] == 0.3
    assert logic.evaluate(0.3, 0.2, airborne=True)[1] == []
    assert kinds(logic.evaluate(0.4, 0.9, airborne=True)[1]) == ['critical_distance_cleared']
    assert logic.evaluate(0.5, None, airborne=True)[1] == []
    event = status.to_event(0.2)
    assert event.kind == 'safety_status' and event.data['min_obstacle_distance'] == 0.3
