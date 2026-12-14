from uav_px4.return_progress import ReturnProgress


def test_ordered_home_disarm():
    progress = ReturnProgress()
    progress.action('RETURN_HOME_DIRECT')
    progress.mode('AUTO_RTL')
    progress.state(0.0, 0.0, 0.0, False)
    assert not progress.home_disarmed
    progress.state(20.0, 0.0, 10.0, True)
    progress.action('RETURN_HOME_DIRECT')
    progress.mode('AUTO_RTL')
    progress.state(20.0, 0.0, 0.0, False)
    assert not progress.home_disarmed
    progress.state(1.0, 1.0, 0.3, False)
    assert progress.home_disarmed


def test_invalid_position_does_not_count():
    progress = ReturnProgress()
    progress.state(float('nan'), 0.0, 10.0, True)
    assert not progress.outbound
