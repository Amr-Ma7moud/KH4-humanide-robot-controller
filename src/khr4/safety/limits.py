"""Safety validation helpers for servo angles, speeds, steps, and calibration."""

from __future__ import annotations

import math
from collections.abc import Iterable, Mapping

from khr4.config import RobotConfig, SafetyConfig, ServoConfig
from khr4.exceptions import CalibrationError, LimitExceededError, SafetyError


def validate_servo_angle(servo: ServoConfig, angle_deg: float) -> float:
    """Validate that ``angle_deg`` is finite and within ``servo`` limits."""
    if isinstance(angle_deg, bool):
        raise LimitExceededError(
            f"Joint {servo.name!r}: angle must be numeric, got {angle_deg!r}"
        )
    value = float(angle_deg)
    if not math.isfinite(value):
        raise LimitExceededError(
            f"Joint {servo.name!r}: angle must be finite, got {angle_deg!r}"
        )
    if not (servo.min_angle_deg <= value <= servo.max_angle_deg):
        raise LimitExceededError(
            f"Joint {servo.name!r}: target {value:.2f} deg outside configured limits "
            f"[{servo.min_angle_deg:.2f}, {servo.max_angle_deg:.2f}]"
        )
    return value


def validate_servo_targets(
    servos: Mapping[str, ServoConfig],
    targets: Mapping[str, float],
) -> dict[str, float]:
    """Validate a mapping of logical joint names to target angles (degrees)."""
    if not targets:
        return {}
    validated: dict[str, float] = {}
    for joint_name, angle_deg in targets.items():
        if joint_name not in servos:
            raise SafetyError(
                f"Unknown joint {joint_name!r}; configured joints: {sorted(servos)}"
            )
        validated[joint_name] = validate_servo_angle(servos[joint_name], angle_deg)
    return validated


def validate_speed(speed: int, safety: SafetyConfig) -> int:
    """Validate a servo speed (1..127) against ``safety.max_speed``."""
    if isinstance(speed, bool) or not isinstance(speed, int):
        raise LimitExceededError(f"Servo speed must be an integer in 1..127, got {speed!r}")
    if not (1 <= speed <= 127):
        raise LimitExceededError(f"Servo speed must be in 1..127, got {speed}")
    if speed > safety.max_speed:
        raise LimitExceededError(
            f"Servo speed {speed} exceeds safety.max_speed ({safety.max_speed})"
        )
    return speed


def validate_step_deltas(
    current_angles: Mapping[str, float],
    target_angles: Mapping[str, float],
    max_step_deg: float,
    *,
    require_current: bool = False,
) -> None:
    """Ensure no single un-interpolated step exceeds ``max_step_deg``."""
    if max_step_deg <= 0:
        raise ValueError(f"max_step_deg must be positive, got {max_step_deg}")
    for joint_name, target in target_angles.items():
        if joint_name not in current_angles:
            if require_current:
                raise SafetyError(
                    f"Missing current angle for joint {joint_name!r} during step-delta validation"
                )
            continue
        current = float(current_angles[joint_name])
        target_val = float(target)
        if not math.isfinite(current) or not math.isfinite(target_val):
            raise LimitExceededError(
                f"Joint {joint_name!r}: angles must be finite for step validation"
            )
        delta = abs(target_val - current)
        if delta > max_step_deg:
            raise LimitExceededError(
                f"Joint {joint_name!r} step delta {delta:.2f} deg exceeds "
                f"max_step_deg ({max_step_deg:.2f} deg); use interpolation or smaller steps."
            )


def validate_hardware_calibration(
    config: RobotConfig,
    joint_names: Iterable[str] | None = None,
) -> None:
    """Block physical hardware motion unless explicit calibration is confirmed."""
    names = list(joint_names) if joint_names is not None else list(config.servos.keys())
    unknown = [name for name in names if name not in config.servos]
    if unknown:
        raise SafetyError(
            f"Unknown joint(s) {unknown}; configured joints: {sorted(config.servos)}"
        )

    if config.mode != "hardware":
        return
    if not config.safety.require_calibration_for_hardware:
        return

    if not config.calibrated:
        raise CalibrationError(
            "Hardware motion blocked: 'calibrated' is False in config. "
            "Verify your KHR-3HV servo IDs, neutral poses, and joint limits before "
            "setting calibrated: true."
        )

    uncalibrated = [
        name
        for name in names
        if not config.servos[name].calibrated
    ]
    if uncalibrated:
        raise CalibrationError(
            f"Hardware motion blocked: uncalibrated joints {uncalibrated}. "
            "Verify and mark each joint calibrated: true in config before running on hardware."
        )
