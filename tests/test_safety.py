"""Tests for safety limits, calibration guards, and SafetyManager."""

import logging

import pytest

from khr4.config import RobotConfig
from khr4.exceptions import CalibrationError, LimitExceededError, SafetyError
from khr4.safety import (
    SafetyManager,
    validate_speed,
    validate_step_deltas,
)
from khr4.simulation.mock_controller import MockController


def _make_config(
    *,
    mode: str = "simulation",
    calibrated: bool = False,
    joint_calibrated: bool = False,
) -> RobotConfig:
    return RobotConfig.from_dict(
        {
            "mode": mode,
            "calibrated": calibrated,
            "safety": {
                "require_calibration_for_hardware": True,
                "default_speed": 40,
                "max_speed": 70,
                "max_step_deg": 25.0,
                "min_battery_volts": 9.2,
            },
            "servos": {
                "head_pan": {
                    "ics_id": 0,
                    "sio": 1,
                    "min_angle_deg": -45.0,
                    "max_angle_deg": 45.0,
                    "neutral_deg": 0.0,
                    "speed": 40,
                    "calibrated": joint_calibrated,
                }
            },
        }
    )


def test_blocks_motion_before_connection_and_initialization() -> None:
    cfg = _make_config()
    ctrl = MockController.from_config(cfg)
    safety = SafetyManager(cfg, ctrl)

    with pytest.raises(SafetyError, match="not connected"):
        safety.validate_targets({"head_pan": 10.0})

    ctrl.connect()
    with pytest.raises(SafetyError, match="not initialized"):
        safety.validate_targets({"head_pan": 10.0})

    safety.mark_initialized()
    assert safety.validate_targets({"head_pan": 10.0}) == {"head_pan": 10.0}
    ctrl.disconnect()


def test_blocks_uncalibrated_hardware_operation() -> None:
    cfg_uncal = _make_config(mode="hardware", calibrated=False, joint_calibrated=False)
    ctrl = MockController.from_config(cfg_uncal)
    ctrl.connect()
    safety = SafetyManager(cfg_uncal, ctrl)
    safety.mark_initialized()

    with pytest.raises(CalibrationError, match="calibrated"):
        safety.validate_targets({"head_pan": 10.0})

    cfg_partial = _make_config(mode="hardware", calibrated=True, joint_calibrated=False)
    safety_partial = SafetyManager(cfg_partial, ctrl)
    safety_partial.mark_initialized()
    with pytest.raises(CalibrationError, match="uncalibrated joints"):
        safety_partial.validate_targets({"head_pan": 10.0})

    cfg_cal = _make_config(mode="hardware", calibrated=True, joint_calibrated=True)
    safety_cal = SafetyManager(cfg_cal, ctrl)
    safety_cal.mark_initialized()
    assert safety_cal.validate_targets({"head_pan": 10.0}) == {"head_pan": 10.0}
    ctrl.disconnect()


def test_rejects_unknown_joint_and_angle_limits_and_step_delta() -> None:
    cfg = _make_config()
    ctrl = MockController.from_config(cfg)
    with ctrl:
        safety = SafetyManager(cfg, ctrl)
        safety.mark_initialized()

        with pytest.raises(SafetyError, match="Unknown joint"):
            safety.validate_targets({"nonexistent": 0.0})

        with pytest.raises(LimitExceededError, match="outside configured limits"):
            safety.validate_targets({"head_pan": 60.0})

        with pytest.raises(LimitExceededError, match="step delta"):
            safety.validate_targets(
                {"head_pan": 40.0},
                current_angles={"head_pan": 0.0},
                enforce_step_limit=True,
            )


def test_speed_and_step_validation_helpers() -> None:
    cfg = _make_config()
    assert validate_speed(40, cfg.safety) == 40
    with pytest.raises(LimitExceededError, match="max_speed"):
        validate_speed(90, cfg.safety)

    validate_step_deltas({"head_pan": 0.0}, {"head_pan": 20.0}, max_step_deg=25.0)
    with pytest.raises(LimitExceededError):
        validate_step_deltas({"head_pan": 0.0}, {"head_pan": 30.0}, max_step_deg=25.0)


def test_emergency_stop_latches_and_frees_servos() -> None:
    cfg = _make_config()
    ctrl = MockController.from_config(cfg)
    with ctrl:
        ctrl.hold([0])
        safety = SafetyManager(cfg, ctrl)
        safety.mark_initialized()

        safety.emergency_stop("user hit stop")
        assert safety.is_estop_active is True
        assert ctrl.get_servo_states()[0].torque_enabled is False

        with pytest.raises(SafetyError, match="emergency stop is active"):
            safety.validate_targets({"head_pan": 5.0})

        safety.reset_emergency_stop()
        assert safety.is_estop_active is False
        assert safety.validate_targets({"head_pan": 5.0}) == {"head_pan": 5.0}


def test_check_battery_logs_warning_when_low(caplog: pytest.LogCaptureFixture) -> None:
    cfg = _make_config()
    ctrl = MockController.from_config(cfg, battery_volts=8.7)
    with ctrl:
        safety = SafetyManager(cfg, ctrl)
        with caplog.at_level(logging.WARNING, logger="khr4"):
            reading = safety.check_battery()
        assert reading.is_low is True
        assert "Low battery voltage" in caplog.text
