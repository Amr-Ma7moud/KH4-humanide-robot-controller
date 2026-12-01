"""Hardware abstraction interface for RCB-4HV and simulated controllers."""

from __future__ import annotations

from abc import ABC, abstractmethod
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from types import TracebackType
from typing import Self

from khr4.constants import (
    MAX_ADC_CHANNEL,
    MAX_ANGLE_DEG,
    MAX_ICS_SERVO_SLOT,
    MIN_ADC_CHANNEL,
    MIN_ANGLE_DEG,
    VALID_BAUDRATES,
    VALID_FRAME_PERIODS_MS,
    compute_ics_slot,
    split_ics_slot,
)


@dataclass(frozen=True, slots=True)
class ServoState:
    """Snapshot of an individual servo channel's state."""

    ics_slot: int
    angle_deg: float
    target_deg: float
    torque_enabled: bool
    moving: bool = False


class ControllerInterface(ABC):
    """Abstract interface implemented by both real RCB-4HV and simulated controllers.

    Upper layers (``Robot``, ``SafetyManager``, ``MotionEngine``) interact only
    with this interface so application logic and motions remain identical across
    hardware and simulation.
    """

    @property
    @abstractmethod
    def is_connected(self) -> bool:
        """Whether the controller transport is currently connected and ready."""

    @property
    @abstractmethod
    def backend_name(self) -> str:
        """Human-readable identifier for this controller backend."""

    @abstractmethod
    def connect(self) -> None:
        """Establish communication with the controller and verify liveness."""

    @abstractmethod
    def disconnect(self) -> None:
        """Close the controller connection safely."""

    @abstractmethod
    def discover_servos(self) -> list[int]:
        """Return sorted ICS slot numbers (0..34) detected on the controller."""

    @abstractmethod
    def hold(self, servo_slots: Sequence[int]) -> None:
        """Enable holding torque (Servo ON) on the specified ICS slots."""

    @abstractmethod
    def free(self, servo_slots: Sequence[int]) -> None:
        """Disable holding torque (Servo FREE) on the specified ICS slots."""

    @abstractmethod
    def set_angles(
        self,
        targets: Mapping[int, float],
        duration_s: float,
    ) -> None:
        """Command target angles (in degrees) over ``duration_s`` seconds."""

    @abstractmethod
    def get_angles(
        self,
        servo_slots: Sequence[int] | None = None,
    ) -> dict[int, float]:
        """Read current angles (in degrees) for the requested or all active slots."""

    @abstractmethod
    def wait_interpolation(self, timeout_s: float | None = None) -> bool:
        """Block until the active board interpolation completes or times out."""

    @abstractmethod
    def is_moving(self) -> bool:
        """Return True if any servo is currently interpolating toward a target."""

    @abstractmethod
    def set_servo_parameters(
        self,
        servo_slots: Sequence[int],
        *,
        speed: int | None = None,
        stretch: int | None = None,
    ) -> None:
        """Configure per-servo speed (1..127) and/or stretch (1..127)."""

    @abstractmethod
    def read_adc_raw(self, channel: int) -> int:
        """Read raw integer ADC value from board channel 0..10."""

    @abstractmethod
    def read_battery_voltage(self) -> float:
        """Read battery voltage in volts from internal ADC channel 0."""

    @abstractmethod
    def read_pio(self) -> int:
        """Read the 10-bit PIO digital input bitmask."""

    @abstractmethod
    def emergency_stop(self) -> None:
        """Attempt immediate safe stop (disable torque / halt active motion)."""

    def __enter__(self) -> Self:
        self.connect()
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc_val: BaseException | None,
        exc_tb: TracebackType | None,
    ) -> None:
        self.disconnect()
