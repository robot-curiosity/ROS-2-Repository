from so101_rl.success import PickupTracker


def test_reaching_and_table_support_cannot_count_as_pickup():
    tracker = PickupTracker()
    for _ in range(100):
        assert not tracker.update(0.08, 0.02, True, True, 0.02)
    for _ in range(100):
        assert not tracker.update(0.02, 0.02, False, True, 0.02)


def test_lift_requires_continuous_half_second_and_grasp_contact():
    tracker = PickupTracker()
    for _ in range(24):
        assert not tracker.update(0.06, 0.02, False, True, 0.02)
    assert tracker.update(0.06, 0.02, False, True, 0.02)
    assert not tracker.update(0.06, 0.02, False, False, 0.02)
    assert tracker.held_seconds == 0
