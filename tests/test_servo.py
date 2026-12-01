"""Tests for the logical Servo abstraction."""

import math

import pytest

from khr4.config import RobotConfig, ServoConfig
from khr4.constants import ICS_CENTER_POSITION, deg_to_ics_position, ics_position_to_deg
from khr4.exceptions import CalibrationError, ControllerConnectionError, LimitExceededError
from khr4.hardware.servo import Servo
from khr4.safety import SafetyManager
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

    assert servo.config == cfg
    assert servo.ics_id == 3
    assert servo.sio == 1
    assert servo.ics_slot == 6
    assert servo.min_angle_deg == -90.0
    assert servo.max_angle_deg == 45.0
    assert servo.neutral_deg == 0.0
    assert servo.trim_deg == 0.0
    assert servo.reversed is True
    assert servo.speed == 35
    assert servo.stretch == 70
    assert servo.calibrated is False
    assert servo.torque_enabled is False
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

        state = servo.get_state()
        assert state.ics_slot == cfg.ics_slot
        assert state.angle_deg == pytest.approx(5.0)
        assert state.target_deg == pytest.approx(5.0)
        assert state.torque_enabled is True
        assert state.moving is False

        servo.free()
        assert servo.torque_enabled is False


def test_servo_trim_ics_conversion_and_error_paths() -> None:
    cfg = ServoConfig(
        name="left_shoulder",
        ics_id=2,
        sio=2,
        min_angle_deg=-60.0,
        max_angle_deg=60.0,
        neutral_deg=5.0,
        trim_deg=3.0,
        reversed=True,
    )
    servo = Servo(cfg)

    # Logical 0 deg + trim 3 deg -> -3 deg in reversed hardware space
    assert servo.logical_to_hardware(0.0) == pytest.approx(-3.0)
    assert servo.hardware_to_logical(-3.0) == pytest.approx(0.0)
    assert servo.logical_to_hardware(10.0) == pytest.approx(-13.0)
    assert servo.hardware_to_logical(-13.0) == pytest.approx(10.0)

    # Raw ICS counts (7500 center, 4000/135 counts per deg)
    assert deg_to_ics_position(0.0) == ICS_CENTER_POSITION
    assert ics_position_to_deg(ICS_CENTER_POSITION) == pytest.approx(0.0)
    assert servo.ics_to_logical(servo.logical_to_ics(15.0)) == pytest.approx(15.0, abs=0.05)

    with pytest.raises(LimitExceededError, match="numeric"):
        servo.hardware_to_logical(True)  # type: ignore[arg-type]
    with pytest.raises(LimitExceededError, match="finite"):
        servo.hardware_to_logical(math.nan)

    ctrl = MockController([cfg.ics_slot], instant_move=True)
    servo.attach_controller(ctrl)
    with ctrl:
        servo.hold()
        with pytest.raises(LimitExceededError):
            servo.move_to(75.0)
        servo.attach_controller(None)
        assert servo.torque_enabled is False

    # Unknown slot on MockController raises ControllerError
    other_ctrl = MockController([0], instant_move=True)
    servo.attach_controller(other_ctrl)
    with other_ctrl:
        from khr4.exceptions import ControllerError

        with pytest.raises(ControllerError, match="not present"):
            servo.read_angle()

    # Empty map returned by a controller raises ControllerConnectionError
    class _EmptyAngleController(MockController):
        def get_angles(self, servo_slots=None):  # type: ignore[override]
            return {}

    empty_ctrl = _EmptyAngleController([cfg.ics_slot], instant_move=True)
    servo.attach_controller(empty_ctrl)
    with empty_ctrl:
        with pytest.raises(ControllerConnectionError, match="did not return an angle"):
            servo.read_angle()


def test_servo_with_safety_manager_blocks_uncalibrated_hardware_and_reflects_estop() -> None:
    robot_cfg = RobotConfig.from_dict(
        {
            "mode": "hardware",
            "calibrated": False,
            "servos": {
                "head_pan": {
                    "ics_id": 0,
                    "sio": 1,
                    "min_angle_deg": -45.0,
                    "max_angle_deg": 45.0,
                    "speed": 40,
                    "calibrated": False,
                }
            },
        }
    )
    ctrl = MockController.from_config(robot_cfg, instant_move=True)
    safety = SafetyManager(robot_cfg, ctrl)
    servo = Servo(robot_cfg.servos["head_pan"], ctrl, safety=safety)

    with ctrl:
        safety.mark_initialized()
        with pytest.raises(CalibrationError):
            servo.hold()
        with pytest.raises(CalibrationError):
            servo.move_to(10.0)
        with pytest.raises(CalibrationError):
            servo.apply_parameters(speed=30)

    # In simulation mode, E-stop clears servo.torque_enabled view
    sim_cfg = RobotConfig.from_dict(
        {
            "mode": "simulation",
            "safety": {"max_speed": 60, "default_speed": 40},
            "servos": {"head_pan": {"ics_id": 0, "sio": 1, "speed": 40}},
        }
    )
    sim_ctrl = MockController.from_config(sim_cfg, instant_move=True)
    sim_safety = SafetyManager(sim_cfg, sim_ctrl)
    sim_servo = Servo(sim_cfg.servos["head_pan"], sim_ctrl)
    sim_servo.attach_safety(sim_safety)
    with sim_ctrl:
        sim_safety.mark_initialized()
        sim_servo.hold()
        assert sim_servo.torque_enabled is True
        sim_servo.move_to(15.0, duration_s=0.1)
        assert sim_servo.read_angle() == pytest.approx(15.0)
        with pytest.raises(LimitExceededError, match="max_speed"):
            sim_servo.apply_parameters(speed=75)
        sim_safety.emergency_stop("test stop")
        assert sim_servo.torque_enabled is False
