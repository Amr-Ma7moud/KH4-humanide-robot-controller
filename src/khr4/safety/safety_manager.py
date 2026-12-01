"""Runtime safety enforcement, calibration checks, and emergency stop handling."""

from __future__ import annotations

from collections.abc import Callable, Iterable, Mapping
from typing import Literal

from khr4.config import RobotConfig
from khr4.exceptions import ControllerError, SafetyError
from khr4.hardware.controller_interface import ControllerInterface
from khr4.safety.limits import (
    validate_hardware_calibration,
    validate_servo_targets,
    validate_speed,
    validate_step_deltas,
)
from khr4.sensors.analog import BatteryMonitor, BatteryReading
from khr4.utils.logging import get_logger

EmergencyStopMode = Literal["free", "hold"]


class SafetyManager:
    """Central runtime safety gate for KHR-3HV / RCB-4HV control.

    Enforces:
        - Explicit initialization & active controller connection before motion.
        - Calibration guard before real hardware motion.
        - Joint angle limits, speed caps, and optional step-delta limits.
        - Software emergency-stop latching, motion cancellation, and explicit
          torque release/hold.
    """

    def __init__(
        self,
        config: RobotConfig,
        controller: ControllerInterface,
        *,
        cancel_callback: Callable[[], None] | None = None,
    ) -> None:
        self._config = config
        self._controller = controller
        self._cancel_callback = cancel_callback
        self._logger = get_logger("safety.manager")
        self._initialized = False
        self._estop_active = False
        self._estop_reason: str | None = None
        self._battery_monitor = BatteryMonitor(
            controller,
            min_volts=config.safety.min_battery_volts,
        )

    def register_cancel_callback(self, callback: Callable[[], None] | None) -> None:
        """Register or clear a callback invoked to abort active host interpolation."""
        self._cancel_callback = callback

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
        if enforce_step_limit:
            if current_angles is None:
                raise SafetyError(
                    "current_angles must be provided when enforce_step_limit=True"
                )
            validate_step_deltas(
                current_angles,
                validated,
                self._config.safety.max_step_deg,
                require_current=True,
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

    def check_battery_if_available(self) -> BatteryReading | None:
        """Read battery voltage when telemetry is available, returning None on failure."""
        if not self._controller.is_connected:
            return None
        try:
            return self.check_battery()
        except ControllerError as exc:
            self._logger.warning("Battery voltage reading unavailable: %s", exc)
            return None

    def emergency_stop(
        self,
        reason: str = "Emergency stop triggered",
        *,
        mode: EmergencyStopMode = "free",
    ) -> None:
        """Latch E-stop, cancel active motion, and free or hold servos.

        Note: Closing the serial port alone does NOT stop an ongoing RCB-4HV
        interpolation or ROM routine; this method actively issues controller
        stop/free/hold commands while connected.
        """
        if mode not in ("free", "hold"):
            raise ValueError(f"E-stop mode must be 'free' or 'hold', got {mode!r}")

        self._estop_active = True
        self._estop_reason = reason
        self._logger.critical("EMERGENCY STOP (mode=%s): %s", mode, reason)

        if self._cancel_callback is not None:
            try:
                self._cancel_callback()
            except Exception as exc:
                self._logger.error("Error in motion cancel callback during E-stop: %s", exc)

        if mode == "hold":
            self._emergency_hold()
            return

        try:
            self._controller.emergency_stop()
        except Exception as exc:
            self._logger.error("Error while executing controller emergency_stop: %s", exc)

    def _emergency_hold(self) -> None:
        if not self._controller.is_connected:
            self._logger.warning("emergency_stop(mode='hold') called while disconnected")
            return
        try:
            slots = sorted({servo.ics_slot for servo in self._config.servos.values()})
            if not slots:
                slots = self._controller.discover_servos()
            if slots:
                current = self._controller.get_angles(slots)
                self._controller.hold(slots)
                if current:
                    self._controller.set_angles(current, duration_s=0.0)
        except Exception as exc:
            self._logger.error("Error while executing controller E-stop hold: %s", exc)

    def reset_emergency_stop(self) -> None:
        """Clear a latched emergency stop after manual inspection."""
        if self._estop_active:
            self._logger.warning("Resetting latched emergency stop (%s)", self._estop_reason)
        self._estop_active = False
        self._estop_reason = None
