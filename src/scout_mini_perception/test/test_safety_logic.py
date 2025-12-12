import math

from scout_mini_perception.safety_logic import StopController, in_stop_zone

HALF_ANGLE = math.radians(30.0)
STOP_DISTANCE = 1.5


def test_person_centred_and_close_is_in_zone():
    assert in_stop_zone(0.0, 1.0, HALF_ANGLE, STOP_DISTANCE)


def test_person_at_stop_distance_is_in_zone():
    assert in_stop_zone(0.0, STOP_DISTANCE, HALF_ANGLE, STOP_DISTANCE)


def test_person_beyond_stop_distance_is_outside_zone():
    assert not in_stop_zone(0.0, STOP_DISTANCE + 0.01, HALF_ANGLE, STOP_DISTANCE)


def test_person_outside_corridor_is_ignored_even_when_close():
    assert not in_stop_zone(math.radians(45.0), 0.5, HALF_ANGLE, STOP_DISTANCE)
    assert not in_stop_zone(-math.radians(45.0), 0.5, HALF_ANGLE, STOP_DISTANCE)


def test_corridor_is_symmetric():
    assert in_stop_zone(-HALF_ANGLE, 1.0, HALF_ANGLE, STOP_DISTANCE)
    assert in_stop_zone(HALF_ANGLE, 1.0, HALF_ANGLE, STOP_DISTANCE)


def test_missing_depth_inside_corridor_fails_safe():
    assert in_stop_zone(0.1, None, HALF_ANGLE, STOP_DISTANCE)
    assert not in_stop_zone(1.0, None, HALF_ANGLE, STOP_DISTANCE)


def test_no_stop_without_observation():
    assert not StopController(hold_time=2.0).stopped(now=0.0)


def test_stop_latches_and_releases_after_hold_time():
    ctrl = StopController(hold_time=2.0)
    ctrl.observe(now=10.0, in_zone=True)
    assert ctrl.stopped(now=10.0)
    assert ctrl.stopped(now=11.9)
    assert not ctrl.stopped(now=12.1)


def test_frames_without_person_do_not_extend_stop():
    ctrl = StopController(hold_time=2.0)
    ctrl.observe(now=0.0, in_zone=True)
    ctrl.observe(now=1.0, in_zone=False)
    assert not ctrl.stopped(now=2.5)


def test_new_sighting_restarts_hold_timer():
    ctrl = StopController(hold_time=2.0)
    ctrl.observe(now=0.0, in_zone=True)
    ctrl.observe(now=1.5, in_zone=True)
    assert ctrl.stopped(now=3.0)
    assert not ctrl.stopped(now=3.6)
