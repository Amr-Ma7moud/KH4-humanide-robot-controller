"""Tests for the logical Servo abstraction."""

import math

import pytest

from khr4.config import ServoConfig
from khr4.exceptions import ControllerConnectionError, LimitExceededError
from khr4.hardware.servo import Servo
from khr4.simulation.mock_controller import MockController


def test_servo_identity_and_limit_checks() -> None:
    cfg = ServoConfig(
        name="right_elbow",
        ics_id=3,
        sio=1,
        min_angle_deg=-90.0,
        max_angle_deg=45.0,
        neutral_deg=0.0,
        reversed=True,
        speed=35,
        stretch=70,
    )
    servo = Servo(cfg)

    assert servo.ics_slot == 6
    assert servo.is_within_limits(0.0) is True
    assert servo.is_within_limits(45.0) is True
    assert servo.is_within_limits(46.0) is False
    assert servo.is_within_limits(math.nan) is False

    with pytest.raises(LimitExceededError):
        servo.validate_angle(50.0)
    with pytest.raises(LimitExceededError):
        servo.validate_angle(math.inf)

    # Reversed polarity flips sign symmetrically
    assert servo.logical_to_hardware(30.0) == -30.0
    assert servo.hardware_to_logical(-30.0) == 30.0


def test_servo_requires_attached_controller_for_io() -> None:
    servo = Servo(ServoConfig(name="head_pan", ics_id=0, sio=1))
    with pytest.raises(ControllerConnectionError, match="No controller attached"):
        servo.hold()


def test_servo_commands_and_feedback_with_mock_controller() -> None:
    cfg = ServoConfig(
        name="right_shoulder",
        ics_id=1,
        sio=1,
        min_angle_deg=-60.0,
        max_angle_deg=60.0,
        neutral_deg=5.0,
        reversed=True,
        speed=30,
        stretch=65,
    )
    ctrl = MockController([cfg.ics_slot], instant_move=True)
    servo = Servo(cfg, ctrl)

    with ctrl:
        servo.hold()
        assert servo.torque_enabled is True
        servo.apply_parameters()
        servo.move_to(25.0, duration_s=0.4)
        # MockController holds the negated hardware angle (-25.0)
        assert ctrl.get_angles([cfg.ics_slot])[cfg.ics_slot] == pytest.approx(-25.0)
        assert servo.read_angle() == pytest.approx(25.0)

        servo.move_to_neutral(duration_s=0.2)
        assert servo.read_angle() == pytest.approx(5.0)

        servo.free()
        assert servo.torque_enabled is False
