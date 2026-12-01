"""Tests for safety limits, calibration guards, and SafetyManager."""

import logging

import pytest

from khr4.config import RobotConfig
from khr4.exceptions import CalibrationError, LimitExceededError, SafetyError
from khr4.safety import (
    SafetyManager,
    validate_hardware_calibration,
    validate_servo_angle,
    validate_servo_targets,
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

    with pytest.raises(SafetyError, match="disconnected"):
        safety.mark_initialized()

    with pytest.raises(SafetyError, match="not connected"):
        safety.validate_targets({"head_pan": 10.0})

    ctrl.connect()
    with pytest.raises(SafetyError, match="not initialized"):
        safety.validate_targets({"head_pan": 10.0})

    safety.mark_initialized()
    assert safety.is_initialized is True
    assert safety.validate_targets({"head_pan": 10.0}) == {"head_pan": 10.0}

    safety.mark_uninitialized()
    assert safety.is_initialized is False
    with pytest.raises(SafetyError, match="not initialized"):
        safety.validate_targets({"head_pan": 10.0})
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

        with pytest.raises(SafetyError, match="current_angles"):
            safety.validate_targets({"head_pan": 10.0}, enforce_step_limit=True)

        with pytest.raises(SafetyError, match="Missing current angle"):
            safety.validate_targets(
                {"head_pan": 10.0},
                current_angles={},
                enforce_step_limit=True,
            )

        with pytest.raises(SafetyError, match="Unknown joint"):
            safety.assert_motion_allowed(["nonexistent"])


def test_speed_and_step_validation_helpers() -> None:
    cfg = _make_config()
    ctrl = MockController.from_config(cfg)
    safety = SafetyManager(cfg, ctrl)

    assert validate_speed(40, cfg.safety) == 40
    assert safety.validate_speed(40) == 40
    with pytest.raises(LimitExceededError, match="max_speed"):
        validate_speed(90, cfg.safety)
    with pytest.raises(LimitExceededError, match="1..127"):
        validate_speed(0, cfg.safety)
    with pytest.raises(LimitExceededError, match="1..127"):
        validate_speed(128, cfg.safety)
    with pytest.raises(LimitExceededError):
        validate_speed(True, cfg.safety)  # type: ignore[arg-type]

    validate_step_deltas({"head_pan": 0.0}, {"head_pan": 20.0}, max_step_deg=25.0)
    validate_step_deltas({"head_pan": 0.0}, {"other": 20.0}, max_step_deg=25.0)
    with pytest.raises(LimitExceededError):
        validate_step_deltas({"head_pan": 0.0}, {"head_pan": 30.0}, max_step_deg=25.0)
    with pytest.raises(ValueError, match="positive"):
        validate_step_deltas({}, {}, max_step_deg=0.0)
    with pytest.raises(LimitExceededError, match="finite"):
        validate_step_deltas({"head_pan": float("nan")}, {"head_pan": 0.0}, max_step_deg=10.0)
    with pytest.raises(LimitExceededError, match="numeric"):
        validate_servo_angle(cfg.servos["head_pan"], True)  # type: ignore[arg-type]
    assert validate_servo_targets(cfg.servos, {}) == {}
    assert validate_servo_targets(cfg.servos, {"head_pan": 5.0}) == {"head_pan": 5.0}
    with pytest.raises(SafetyError, match="Unknown joint"):
        validate_servo_targets(cfg.servos, {"nonexistent": 0.0})

    cfg_no_req = RobotConfig.from_dict(
        {
            "mode": "hardware",
            "calibrated": False,
            "safety": {"require_calibration_for_hardware": False},
            "servos": {"head_pan": {"ics_id": 0}},
        }
    )
    validate_hardware_calibration(cfg_no_req)


def test_emergency_stop_latches_and_frees_servos() -> None:
    cfg = _make_config()
    ctrl = MockController.from_config(cfg)
    cancelled = False

    def _on_cancel() -> None:
        nonlocal cancelled
        cancelled = True

    with ctrl:
        ctrl.hold([0])
        safety = SafetyManager(cfg, ctrl)
        safety.register_cancel_callback(_on_cancel)
        safety.mark_initialized()

        safety.emergency_stop("user hit stop")
        assert cancelled is True
        assert safety.is_estop_active is True
        assert safety.estop_reason == "user hit stop"
        assert ctrl.get_servo_states()[0].torque_enabled is False

        with pytest.raises(SafetyError, match="emergency stop is active"):
            safety.validate_targets({"head_pan": 5.0})

        with pytest.raises(ValueError, match="E-stop mode"):
            safety.emergency_stop("bad mode", mode="invalid")  # type: ignore[arg-type]

        safety.reset_emergency_stop()
        safety.reset_emergency_stop()  # idempotent when already inactive
        assert safety.is_estop_active is False
        assert safety.estop_reason is None
        assert safety.validate_targets({"head_pan": 5.0}) == {"head_pan": 5.0}


def test_emergency_stop_hold_mode_and_fault_resilience() -> None:
    cfg = _make_config()
    ctrl = MockController.from_config(cfg, instant_move=False)

    # Disconnected hold mode logs warning and returns cleanly
    safety_disc = SafetyManager(cfg, ctrl)
    safety_disc.emergency_stop("hold while disconnected", mode="hold")
    assert safety_disc.is_estop_active is True

    with ctrl:
        ctrl.hold([0])
        ctrl.set_angles({0: 30.0}, duration_s=5.0)
        safety = SafetyManager(cfg, ctrl)
        safety.mark_initialized()

        safety.emergency_stop("hold posture", mode="hold")
        assert safety.is_estop_active is True
        assert ctrl.get_servo_states()[0].torque_enabled is True
        assert ctrl.is_moving() is False

        # Hold mode with empty servos discovers servos and handles errors
        empty_cfg = RobotConfig.from_dict({"mode": "simulation"})
        empty_safety = SafetyManager(empty_cfg, ctrl)
        empty_safety.emergency_stop("hold empty cfg", mode="hold")
        assert empty_safety.is_estop_active is True

        ctrl.inject_timeout()
        empty_safety.emergency_stop("hold timeout", mode="hold")
        assert empty_safety.is_estop_active is True

        # Hold mode when no servos discovered and when get_angles returns {}
        no_servo_ctrl = MockController([], instant_move=True)
        with no_servo_ctrl:
            SafetyManager(empty_cfg, no_servo_ctrl).emergency_stop("no servos", mode="hold")

        class _EmptyAnglesController(MockController):
            def get_angles(self, servo_slots=None):  # type: ignore[override]
                return {}

        empty_angles_ctrl = _EmptyAnglesController([0], instant_move=True)
        with empty_angles_ctrl:
            SafetyManager(cfg, empty_angles_ctrl).emergency_stop("empty angles", mode="hold")

    # Cancel callback raising and controller.emergency_stop raising still latch
    class _FailingStopController(MockController):
        def emergency_stop(self) -> None:
            raise RuntimeError("stop boom")

    failing_ctrl = _FailingStopController([0])
    failing_safety = SafetyManager(
        cfg,
        failing_ctrl,
        cancel_callback=lambda: (_ for _ in ()).throw(RuntimeError("cancel boom")),
    )
    failing_safety.emergency_stop("fault during stop")
    assert failing_safety.is_estop_active is True


def test_check_battery_logs_warning_when_low(caplog: pytest.LogCaptureFixture) -> None:
    cfg = _make_config()
    ctrl = MockController.from_config(cfg, battery_volts=8.7)
    safety = SafetyManager(cfg, ctrl)
    assert safety.check_battery_if_available() is None

    with ctrl:
        with caplog.at_level(logging.WARNING, logger="khr4"):
            reading = safety.check_battery()
        assert reading.is_low is True
        assert "Low battery voltage" in caplog.text

        ctrl.set_battery_voltage(10.5)
        assert safety.check_battery().is_low is False

        ctrl.inject_timeout()
        assert safety.check_battery_if_available() is None
