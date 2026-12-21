from lerobot_robot_sourccey.robots.sourccey.modules.websocket_relay.manager import LookupFailures


def test_outage_is_bounded_and_recovery_resets_retry():
    failures = LookupFailures()
    assert [failures.failed(i) for i in range(5)] == [
        (2, True), (4, False), (8, False), (12, False), (12, False)
    ]
    assert failures.failed(60) == (12, True)
    assert failures.recovered() == 6
    assert failures.recovered() == 0
    assert failures.failed(61) == (2, True)


def test_robot_history_is_bounded_and_only_records_transitions():
    from lerobot_robot_sourccey.robots.sourccey.host_runtime import Activity

    log = Activity()
    for _ in range(100):
        log.record("relay", "timeout")
    assert len(log.events) == 1
    for _ in range(13):
        log.record("actions", "enabled")
        log.record("actions", "disabled")
    assert len(log.events) == 20
    assert log.events[-1]["event"] == "actions.disabled"
    assert set(log.events[-1]) == {"at", "event"}

