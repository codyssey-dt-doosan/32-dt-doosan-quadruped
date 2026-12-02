import math

from mpc_controller.stability import StabilityGovernor, attitude


def test_normal_ramp_is_allowed_but_sideways_tip_is_held():
    g = StabilityGovernor()
    for i in range(20):
        v, _, status = g.update(0.4, 0., i*0.1, (0., -14., 0.))
    assert v == 0.4 and status == "tracking"
    assert g.update(0.4, 0.7, 2., (23., 0., 0.)) == (0., 0., "stability_hold")


def test_missing_invalid_imu_and_fast_tipping_stop_immediately():
    for sample in (None, (float("nan"), 0, 0), (0, 0, 145), (0, 33, 0)):
        g = StabilityGovernor()
        for i in range(20):
            g.update(0.8, 0.7, i*0.1, (0, 0, 0))
        assert g.update(0.8, 0.7, 2., sample)[:2] == (0., 0.)


def test_hold_requires_continuous_settling_and_resumes_gently():
    g = StabilityGovernor()
    g.update(0.8, 0., 0., (24, 0, 0))
    assert g.update(0.8, 0., .7, (7, 0, 0))[0] == 0  # still wobbling
    assert g.update(0.8, 0., 1.4, (0, 0, 0))[0] == 0
    v, _, status = g.update(0.8, 0., 1.6, (0, 0, 0))
    assert 0 < v <= .12 and status == "tracking"


def test_acceleration_turning_and_stop_limits():
    g = StabilityGovernor()
    assert math.isclose(g.update(.8, 0., 0., (0, 0, 0))[0], .06)
    for i in range(1, 30):
        v, w, _ = g.update(.8, .7, i*.1, (0, 0, 0))
        assert abs(v*w) <= .35 + 1e-9
    assert g.update(0., 0., 3., (0, 0, 0))[:2] == (0., 0.)


def test_wobble_reduces_command_and_reversed_clock_does_not_jump():
    g = StabilityGovernor()
    for i in range(30):
        g.update(.8, 0., i*.1, (0, 0, 0))
    v, _, status = g.update(.8, 0., 3., (18, 0, 0))
    assert 0 < v < .5 and status == "attitude_limited"
    assert 0 <= g.update(.8, 0., 0., (0, 0, 0))[0] <= .06


def test_quaternion_validation_and_pitch_sign():
    assert attitude((0, 0, 0, 0), (0, 0, 0)) is None
    assert attitude((0, 0, 0, 1), (float("inf"), 0, 0)) is None
    angle = math.radians(-14)/2
    roll, pitch, rate = attitude((0, math.sin(angle), 0, math.cos(angle)), (0, .5, 0))
    assert abs(roll) < 1e-9 and math.isclose(pitch, -14)
    assert math.isclose(rate, math.degrees(.5))
