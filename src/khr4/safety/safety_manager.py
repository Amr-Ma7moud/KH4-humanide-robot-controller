"""Runtime safety enforcement, calibration checks, and emergency stop handling."""

from __future__ import annotations

from collections.abc import Iterable, Mapping

from khr4.config import RobotConfig
from khr4.exceptions import SafetyError
from khr4.hardware.controller_interface import ControllerInterface
from khr4.safety.limits import (
    validate_hardware_calibration,
    validate_servo_targets,
    validate_speed,
    validate_step_deltas,
)
from khr4.sensors.analog import BatteryMonitor, BatteryReading
from khr4.utils.logging import get_logger


class SafetyManager:
    """Central runtime safety gate for KHR-3HV / RCB-4HV control.

    Enforces:
        - Explicit initialization & active controller connection before motion.
        - Calibration guard before real hardware motion.
        - Joint angle limits, speed caps, and optional step-delta limits.
        - Software emergency-stop latching and explicit torque release.
    """

    def __init__(
        self,
        config: RobotConfig,
        controller: ControllerInterface,
    ) -> None:
        self._config = config
        self._controller = controller
        self._logger = get_logger("safety.manager")
        self._initialized = False
        self._estop_active = False
        self._estop_reason: str | None = None
        self._battery_monitor = BatteryMonitor(
            controller,
            min_volts=config.safety.min_battery_volts,
        )

    @property
    def is_initialized(self) -> bool:
        return self._initialized

    @property
    def is_estop_active(self) -> bool:
        return self._estop_active

    @property
    def estop_reason(self) -> str | None:
        return self._estop_reason

    def mark_initialized(self) -> None:
        """Mark the robot initialized after connection & safety checks succeed."""
        if not self._controller.is_connected:
            raise SafetyError("Cannot mark initialized while controller is disconnected.")
        self._initialized = True
        self._logger.info(
            "SafetyManager initialized (mode=%s, calibrated=%s)",
            self._config.mode,
            self._config.calibrated,
        )

    def mark_uninitialized(self) -> None:
        """Clear initialization flag (e.g., on disconnect)."""
        self._initialized = False

    def assert_motion_allowed(self, joint_names: Iterable[str] | None = None) -> None:
        """Verify connection, initialization, E-stop state, and calibration."""
        if self._estop_active:
            raise SafetyError(
                f"Motion blocked: emergency stop is active ({self._estop_reason}). "
                "Call reset_emergency_stop() after verifying robot safety."
            )
        if not self._controller.is_connected:
            raise SafetyError("Motion blocked: controller is not connected.")
        if not self._initialized:
            raise SafetyError(
                "Motion blocked: robot is not initialized. Call connect() first."
            )
        validate_hardware_calibration(self._config, joint_names)

    def validate_targets(
        self,
        targets: Mapping[str, float],
        *,
        current_angles: Mapping[str, float] | None = None,
        enforce_step_limit: bool = False,
    ) -> dict[str, float]:
        """Authorize and validate target joint angles before sending to hardware."""
        self.assert_motion_allowed(targets.keys())
        validated = validate_servo_targets(self._config.servos, targets)
        if enforce_step_limit and current_angles is not None:
            validate_step_deltas(
                current_angles,
                validated,
                self._config.safety.max_step_deg,
            )
        return validated

    def validate_speed(self, speed: int) -> int:
        """Validate a servo speed against ``safety.max_speed``."""
        return validate_speed(speed, self._config.safety)

    def check_battery(self) -> BatteryReading:
        """Read battery voltage and log a warning if below configured threshold."""
        reading = self._battery_monitor.read()
        if reading.is_low:
            self._logger.warning(
                "Low battery voltage detected: %.2f V (threshold %.2f V)",
                reading.volts,
                self._battery_monitor.min_volts,
            )
        return reading

    def emergency_stop(self, reason: str = "Emergency stop triggered") -> None:
        """Latch E-stop, free servos, and halt onboard ROM programs where supported.

        Note: Closing the serial port alone does NOT stop an ongoing RCB-4HV
        interpolation or ROM routine; this method actively issues controller
        stop/free commands while connected.
        """
        self._estop_active = True
        self._estop_reason = reason
        self._logger.critical("EMERGENCY STOP: %s", reason)
        try:
            self._controller.emergency_stop()
        except Exception as exc:
            self._logger.error("Error while executing controller emergency_stop: %s", exc)

    def reset_emergency_stop(self) -> None:
        """Clear a latched emergency stop after manual inspection."""
        if self._estop_active:
            self._logger.warning("Resetting latched emergency stop (%s)", self._estop_reason)
        self._estop_active = False
        self._estop_reason = None
