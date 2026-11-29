from mpc_controller.fall_link import SelfRelease, fall_resume, yields


def test_yields_only_in_joint_mode_and_fall_states():
    assert yields("joint", "fallen") and yields("joint", "recovering") and yields("joint", "failed")
    assert not yields("joint", "idle") and not yields("joint", "recovered")
    assert not yields("set_pose", "fallen")


def test_fall_resume_recovering_without_fallen_sets_seen():
    assert fall_resume("recovering", False) == (False, True)
    assert fall_resume("recovered", True) == (True, True)


def test_fall_resume_failed_sets_seen():
    assert fall_resume("failed", False) == (False, True)


def test_fall_resume_recovered_without_fall_is_ignored():
    assert fall_resume("recovered", False) == (False, False)


def test_self_release_needs_continuous_hold():
    s = SelfRelease(20.0, 0.5)
    assert not s.update(0.0, 10.0, True)
    assert not s.update(0.3, 25.0, True)  # 끊김 → 처음부터
    assert not s.update(0.4, 10.0, True)
    assert not s.update(0.8, 10.0, True)
    assert s.update(0.9, 10.0, True)


def test_self_release_requires_fresh_sensors():
    s = SelfRelease(20.0, 0.5)
    s.update(0.0, 5.0, True)
    assert not s.update(0.6, 5.0, False)


def test_self_release_reset_restarts_window():
    s = SelfRelease(20.0, 0.5)
    s.update(0.0, 5.0, True)
    s.reset()
    assert not s.update(0.6, 5.0, True)
