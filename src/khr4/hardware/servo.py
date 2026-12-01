"""Logical servo abstraction mapping joint names to physical ICS channels."""

from __future__ import annotations

import math

from khr4.config import ServoConfig
from khr4.exceptions import ControllerConnectionError, LimitExceededError
from khr4.hardware.controller_interface import ControllerInterface
from khr4.safety.limits import validate_servo_angle


class Servo:
    """High-level representation of a single logical robot joint.

    Wraps a :class:`ServoConfig` (physical ICS ID, SIO bus, limits, reverse
    polarity, speed, stretch) and optionally delegates commands to a
    :class:`ControllerInterface`.

    Angle convention:
        - ``min_angle_deg``, ``max_angle_deg``, and ``neutral_deg`` are defined
          in **logical joint space**.
        - If ``reversed`` is ``True``, logical angles are negated before
          sending to the controller (and negated back when reading).
    """

    def __init__(
        self,
        config: ServoConfig,
        controller: ControllerInterface | None = None,
    ) -> None:
        self._config = config
        self._controller = controller
        self._torque_enabled = False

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
        return self._torque_enabled

    def is_within_limits(self, angle_deg: float) -> bool:
        """Return True if ``angle_deg`` is finite and within configured bounds."""
        if not math.isfinite(angle_deg):
            return False
        return self._config.min_angle_deg <= angle_deg <= self._config.max_angle_deg

    def validate_angle(self, angle_deg: float) -> float:
        """Validate ``angle_deg`` against configured limits and return float."""
        return validate_servo_angle(self._config, angle_deg)

    def logical_to_hardware(self, angle_deg: float) -> float:
        """Validate a logical angle and convert it to controller angle space."""
        validated = self.validate_angle(angle_deg)
        return -validated if self._config.reversed else validated

    def hardware_to_logical(self, hw_angle_deg: float) -> float:
        """Convert a controller angle back into logical joint space."""
        value = float(hw_angle_deg)
        if not math.isfinite(value):
            raise LimitExceededError(
                f"Servo {self.name!r}: hardware angle must be finite, got {hw_angle_deg!r}"
            )
        return -value if self._config.reversed else value

    def attach_controller(self, controller: ControllerInterface | None) -> None:
        """Attach or detach a controller instance."""
        self._controller = controller
        if controller is None:
            self._torque_enabled = False

    def hold(self) -> None:
        """Enable holding torque on this servo."""
        ctrl = self._require_controller()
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
        hw_angle = self.logical_to_hardware(angle_deg)
        ctrl.set_angles({self.ics_slot: hw_angle}, duration_s=duration_s)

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
