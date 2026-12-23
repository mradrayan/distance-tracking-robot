import pytest

from robot.controllers import PD, BangBang, DeadBand, make_controller


def test_bangbang_drives_toward_setpoint():
    c = BangBang(setpoint=20, speed=60)
    assert c.update(30, 0.05) == 60     # too far: forward
    assert c.update(10, 0.05) == -60    # too close: reverse
    assert c.update(20, 0.05) == 0


def test_deadband_rests_inside_band():
    c = DeadBand(setpoint=20, band=3, speed=60)
    assert c.update(22, 0.05) == 0
    assert c.update(17.5, 0.05) == 0
    assert c.update(24, 0.05) == 60
    assert c.update(16, 0.05) == -60
    assert c.in_band(21) and not c.in_band(25)


def test_pd_proportional_on_first_reading():
    c = PD(setpoint=20, kp=2, kd=1)
    assert c.update(30, 0.05) == pytest.approx(20)   # no derivative yet


def test_pd_derivative_brakes_when_closing_fast():
    c = PD(setpoint=20, kp=2, kd=1)
    c.update(30, 0.1)
    out = c.update(28, 0.1)              # error fell by 2 cm in 0.1 s
    assert out == pytest.approx(2 * 8 + 1 * (-20))


def test_pd_output_is_clamped():
    assert PD(setpoint=20, kp=10).update(150, 0.05) == 100
    assert PD(setpoint=20, kp=10).update(0, 0.05) == -100


def test_pd_stops_within_tolerance():
    assert PD(setpoint=20, tolerance=0.5).update(20.3, 0.05) == 0


def test_make_controller_rejects_unknown_mode():
    with pytest.raises(ValueError):
        make_controller("pid", 20)
