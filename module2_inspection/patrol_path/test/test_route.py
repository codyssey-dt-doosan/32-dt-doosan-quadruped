from patrol_path.route import PatrolRoute


def points(last_dwell=0):
    return [dict(name='Inspect', x=2, y=0, yaw=0, dwell_s=1),
            dict(name='Home', x=0, y=0, yaw=0, dwell_s=last_dwell)]


def test_single_patrol_finishes_at_home_and_keeps_homing_goal():
    route = PatrolRoute(points(), repeat=False)
    assert route.step((2, 0), 0)[2] == 'dwell'
    assert route.step((2, 0), 1)[1]['name'] == 'Home'
    target, wp, phase = route.step((0, 0), 2)
    assert phase == 'complete' and wp['name'] == 'Home' and target == (0, 0)
    # A drift must keep the Home goal, rather than start another lap.
    assert route.step((0.7, 0), 3) == (target, wp, phase)


def test_last_dwell_is_observed_before_completion():
    route = PatrolRoute(points(last_dwell=2), repeat=False)
    route.step((2, 0), 0)
    route.step((2, 0), 1)
    assert route.step((0, 0), 2)[2] == 'dwell'
    assert route.step((0, 0), 3.9)[2] == 'dwell'
    assert route.step((0, 0), 4)[2] == 'complete'


def test_legacy_default_starts_another_lap():
    route = PatrolRoute(points())
    route.step((2, 0), 0)
    route.step((2, 0), 1)
    target, wp, phase = route.step((0, 0), 2)
    assert wp['name'] == 'Inspect' and phase == 'goto' and not route.completed


def test_sensor_gap_restarts_inspection_dwell():
    route = PatrolRoute(points(), repeat=False)
    route.step((2, 0), 0)
    route.suspend()
    assert route.step((2, 0), 10)[2] == 'dwell'
    assert route.step((2, 0), 10.5)[2] == 'dwell'
    assert route.step((2, 0), 11)[1]['name'] == 'Home'


def test_inspection_waits_for_camera_heading_and_restarts_dwell_after_drift():
    route = PatrolRoute([dict(name='Gauge',x=0,y=0,yaw=1.5,dwell_s=5,align_yaw=True),dict(name='Home',x=2,y=0,yaw=0)],repeat=False)
    assert route.step((0,0),0,0)[2]=='align'
    assert route.step((0,0),10,0)[2]=='align'
    assert route.step((0,0),11,1.5)[2]=='dwell'
    assert route.step((0,0),13,0)[2]=='align'
    assert route.step((0,0),14,1.5)[2]=='dwell'
    assert route.step((0,0),18,1.5)[2]=='dwell'
    assert route.step((0,0),19,1.5)[1]['name']=='Home'
