"""Logical servo abstraction mapping joint names to physical ICS channels."""

from __future__ import annotations

import math
from typing import TYPE_CHECKING

from khr4.config import ServoConfig
from khr4.constants import (
    deg_to_ics_position,
    ics_position_to_deg,
)
from khr4.exceptions import ControllerConnectionError, LimitExceededError
from khr4.hardware.controller_interface import ControllerInterface, ServoState
from khr4.safety.limits import validate_servo_angle

if TYPE_CHECKING:
    from khr4.safety.safety_manager import SafetyManager


class Servo:
    """High-level representation of a single logical robot joint.

    Wraps a :class:`ServoConfig` (physical ICS ID, SIO bus, limits, neutral
    pose, trim offset, reverse polarity, speed, stretch) and optionally
    delegates commands to a :class:`ControllerInterface` and
    :class:`SafetyManager`.

    Angle convention:
        - ``min_angle_deg``, ``max_angle_deg``, and ``neutral_deg`` are defined
          in **logical joint space** (where ``neutral_deg`` is the logical
          ready/park angle).
        - ``trim_deg`` shifts logical angles before applying ``reversed`` sign
          (``hw_angle = -(angle + trim_deg)`` if ``reversed`` else
          ``angle + trim_deg``).
    """

    def __init__(
        self,
        config: ServoConfig,
        controller: ControllerInterface | None = None,
        *,
        safety: SafetyManager | None = None,
    ) -> None:
        self._config = config
        self._controller = controller
        self._safety = safety
        self._torque_enabled = False
        self._last_target_deg: float | None = None

    @property
    def config(self) -> ServoConfig:
        return self._config

    @property
    def name(self) -> str:
        return self._config.name

    @property
    def ics_id(self) -> int:
        return self._config.ics_id

    @property
    def sio(self) -> int:
        return self._config.sio

    @property
    def ics_slot(self) -> int:
        return self._config.ics_slot

    @property
    def min_angle_deg(self) -> float:
        return self._config.min_angle_deg

    @property
    def max_angle_deg(self) -> float:
        return self._config.max_angle_deg

    @property
    def neutral_deg(self) -> float:
        return self._config.neutral_deg

    @property
    def trim_deg(self) -> float:
        return self._config.trim_deg

    @property
    def reversed(self) -> bool:
        return self._config.reversed

    @property
    def speed(self) -> int:
        return self._config.speed

    @property
    def stretch(self) -> int:
        return self._config.stretch

    @property
    def calibrated(self) -> bool:
        return self._config.calibrated

    @property
    def torque_enabled(self) -> bool:
        if self._controller is None:
            return False
        if self._safety is not None and self._safety.is_estop_active:
            return False
        return self._torque_enabled

    def is_within_limits(self, angle_deg: float) -> bool:
        """Return True if ``angle_deg`` is finite and within configured bounds."""
        if isinstance(angle_deg, bool) or not math.isfinite(angle_deg):
            return False
        return self._config.min_angle_deg <= angle_deg <= self._config.max_angle_deg

    def validate_angle(self, angle_deg: float) -> float:
        """Validate ``angle_deg`` against configured limits and return float."""
        return validate_servo_angle(self._config, angle_deg)

    def logical_to_hardware(self, angle_deg: float) -> float:
        """Validate a logical angle and convert it to controller angle space."""
        validated = self.validate_angle(angle_deg)
        trimmed = validated + self._config.trim_deg
        return -trimmed if self._config.reversed else trimmed

    def hardware_to_logical(self, hw_angle_deg: float) -> float:
        """Convert a controller angle back into logical joint space."""
        if isinstance(hw_angle_deg, bool):
            raise LimitExceededError(
                f"Servo {self.name!r}: hardware angle must be numeric, got {hw_angle_deg!r}"
            )
        value = float(hw_angle_deg)
        if not math.isfinite(value):
            raise LimitExceededError(
                f"Servo {self.name!r}: hardware angle must be finite, got {hw_angle_deg!r}"
            )
        signed = -value if self._config.reversed else value
        return signed - self._config.trim_deg

    def logical_to_ics(self, angle_deg: float) -> int:
        """Validate a logical angle and convert it to a raw ICS position (3500..11500)."""
        return deg_to_ics_position(self.logical_to_hardware(angle_deg))

    def ics_to_logical(self, position: int) -> float:
        """Convert a raw ICS position (3500..11500) to logical joint degrees."""
        return self.hardware_to_logical(ics_position_to_deg(position))

    def attach_controller(self, controller: ControllerInterface | None) -> None:
        """Attach or detach a controller instance."""
        self._controller = controller
        if controller is None:
            self._torque_enabled = False

    def attach_safety(self, safety: SafetyManager | None) -> None:
        """Attach or detach a :class:`SafetyManager` instance."""
        self._safety = safety

    def sync_torque_state(self, enabled: bool) -> None:
        """Update cached torque state after a batched controller hold/free call."""
        self._torque_enabled = bool(enabled) if self._controller is not None else False

    def hold(self) -> None:
        """Enable holding torque on this servo."""
        ctrl = self._require_controller()
        if self._safety is not None:
            self._safety.assert_motion_allowed([self.name])
        ctrl.hold([self.ics_slot])
        self._torque_enabled = True

    def free(self) -> None:
        """Disable holding torque on this servo."""
        ctrl = self._require_controller()
        ctrl.free([self.ics_slot])
        self._torque_enabled = False

    def move_to(self, angle_deg: float, duration_s: float = 0.5) -> None:
        """Validate and command a target angle over ``duration_s`` seconds."""
        ctrl = self._require_controller()
        if self._safety is not None:
            validated = self._safety.validate_targets({self.name: angle_deg})
            target_deg = validated[self.name]
        else:
            target_deg = self.validate_angle(angle_deg)
        hw_angle = self.logical_to_hardware(target_deg)
        ctrl.set_angles({self.ics_slot: hw_angle}, duration_s=duration_s)
        self._last_target_deg = target_deg

    def move_to_neutral(self, duration_s: float = 0.5) -> None:
        """Move this servo to its configured ``neutral_deg`` position."""
        self.move_to(self.neutral_deg, duration_s=duration_s)

    def read_angle(self) -> float:
        """Read current angle in logical joint degrees.

        Note: On standard KHR-3HV KRS-2552RHV servos (ICS 3.0/3.5), feedback
        comes from the RCB-4 servo record rather than passive manual rotation
        while torque is off.
        """
        ctrl = self._require_controller()
        angles = ctrl.get_angles([self.ics_slot])
        if self.ics_slot not in angles:
            raise ControllerConnectionError(
                f"Servo {self.name!r} (slot {self.ics_slot}) did not return an angle."
            )
        return self.hardware_to_logical(angles[self.ics_slot])

    def get_state(self) -> ServoState:
        """Return a logical :class:`ServoState` snapshot for this servo."""
        ctrl = self._require_controller()
        current_deg = self.read_angle()
        target_deg = current_deg if self._last_target_deg is None else self._last_target_deg
        return ServoState(
            ics_slot=self.ics_slot,
            angle_deg=current_deg,
            target_deg=target_deg,
            torque_enabled=self.torque_enabled,
            moving=ctrl.is_moving(),
        )

    def apply_parameters(
        self,
        *,
        speed: int | None = None,
        stretch: int | None = None,
    ) -> None:
        """Apply speed and/or stretch parameters (defaults to config values)."""
        ctrl = self._require_controller()
        target_speed = self._config.speed if speed is None else speed
        target_stretch = self._config.stretch if stretch is None else stretch
        if self._safety is not None:
            self._safety.assert_motion_allowed([self.name])
            target_speed = self._safety.validate_speed(target_speed)
        ctrl.set_servo_parameters(
            [self.ics_slot],
            speed=target_speed,
            stretch=target_stretch,
        )

    def _require_controller(self) -> ControllerInterface:
        if self._controller is None:
            raise ControllerConnectionError(
                f"No controller attached to Servo {self.name!r}"
            )
        return self._controller
