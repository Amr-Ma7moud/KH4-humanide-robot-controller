"""Hardware abstraction interface for RCB-4HV and simulated controllers."""

from __future__ import annotations

from abc import ABC, abstractmethod
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from types import TracebackType
from typing import Self

VALID_BAUDRATES: tuple[int, ...] = (115200, 625000, 1250000)
VALID_FRAME_PERIODS_MS: tuple[int, ...] = (10, 15, 20, 25)
MAX_ICS_SERVO_SLOT = 34  # 35 servo slots (0..34); slot 35 is reserved for KRR
MIN_ANGLE_DEG = -135.0
MAX_ANGLE_DEG = 135.0
MIN_ADC_CHANNEL = 0
MAX_ADC_CHANNEL = 10


def compute_ics_slot(ics_id: int, sio: int = 1) -> int:
    """Convert a servo's physical ICS ID and SIO bus group to board ICS slot.

    Verified from Kondo ``Rcb4BaseLib.py`` and ``iory/rcb4``:
    ``ics_slot = ics_id * 2 + (sio - 1)``, where ``sio=1`` covers SIO1-4 and
    ``sio=2`` covers SIO5-8.
    """
    if sio not in (1, 2):
        raise ValueError(f"sio must be 1 (SIO1-4) or 2 (SIO5-8), got {sio}")
    if not (0 <= ics_id <= 31):
        raise ValueError(f"ics_id must be in range 0..31, got {ics_id}")
    slot = ics_id * 2 + (sio - 1)
    if not (0 <= slot <= MAX_ICS_SERVO_SLOT):
        raise ValueError(
            f"Computed ICS slot {slot} (ics_id={ics_id}, sio={sio}) "
            f"exceeds board servo slot range 0..{MAX_ICS_SERVO_SLOT}"
        )
    return slot


def split_ics_slot(ics_slot: int) -> tuple[int, int]:
    """Return ``(ics_id, sio)`` from a board ICS slot index (0..34)."""
    if not (0 <= ics_slot <= MAX_ICS_SERVO_SLOT):
        raise ValueError(
            f"ics_slot must be in range 0..{MAX_ICS_SERVO_SLOT}, got {ics_slot}"
        )
    return ics_slot // 2, (ics_slot % 2) + 1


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
