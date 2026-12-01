"""Stateful in-memory simulation controller for offline development and tests."""

from __future__ import annotations

import threading
import time
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any

from khr4.exceptions import (
    CommunicationTimeoutError,
    ControllerConnectionError,
    ControllerError,
)
from khr4.hardware.controller_interface import (
    MAX_ADC_CHANNEL,
    MAX_ANGLE_DEG,
    MAX_ICS_SERVO_SLOT,
    MIN_ADC_CHANNEL,
    MIN_ANGLE_DEG,
    ControllerInterface,
    ServoState,
)
from khr4.utils.logging import get_logger

if TYPE_CHECKING:
    from khr4.config import RobotConfig

BATTERY_VOLTS_PER_COUNT = 25.0 / 1024.0


@dataclass
class _MockServoSlot:
    ics_slot: int
    angle_deg: float = 0.0
    start_angle_deg: float = 0.0
    target_deg: float = 0.0
    torque_enabled: bool = False
    speed: int = 40
    stretch: int = 60
    move_start_time: float = 0.0
    move_end_time: float = 0.0

    def current_angle(self, now: float) -> float:
        if not self.is_moving(now):
            return self.target_deg if self.move_end_time > 0 else self.angle_deg
        span = self.move_end_time - self.move_start_time
        if span <= 0:
            return self.target_deg
        progress = min(1.0, max(0.0, (now - self.move_start_time) / span))
        return self.start_angle_deg + (self.target_deg - self.start_angle_deg) * progress

    def is_moving(self, now: float) -> bool:
        return self.move_end_time > now


class MockController(ControllerInterface):
    """In-memory implementation of ``ControllerInterface`` without hardware.

    Supports both real-time linear interpolation (default) and deterministic
    virtual time via ``clock`` or ``instant_move=True`` for fast unit tests.
    """

    def __init__(
        self,
        servo_slots: Sequence[int] | None = None,
        *,
        initial_angles: Mapping[int, float] | None = None,
        battery_volts: float = 10.2,
        instant_move: bool = False,
        clock: Callable[[], float] | None = None,
    ) -> None:
        self._logger = get_logger("simulation.mock_controller")
        self._clock = clock or time.monotonic
        self._instant_move = instant_move
        self._lock = threading.RLock()
        self._connected = False
        self._timeout_next_call = False
        self._pio_state = 0
        self._command_history: list[dict[str, Any]] = []

        slots = list(servo_slots) if servo_slots is not None else [0, 2, 4, 6]
        self._servos: dict[int, _MockServoSlot] = {}
        for slot in slots:
            self._validate_slot(slot)
            init_angle = float(initial_angles.get(slot, 0.0)) if initial_angles else 0.0
            self._servos[slot] = _MockServoSlot(
                ics_slot=slot,
                angle_deg=init_angle,
                start_angle_deg=init_angle,
                target_deg=init_angle,
            )

        self._adc_raw: dict[int, int] = {ch: 0 for ch in range(MIN_ADC_CHANNEL, MAX_ADC_CHANNEL + 1)}
        self.set_battery_voltage(battery_volts)

    @classmethod
    def from_config(
        cls,
        config: RobotConfig,
        *,
        battery_volts: float = 10.2,
        instant_move: bool = False,
        clock: Callable[[], float] | None = None,
    ) -> MockController:
        """Create a ``MockController`` populated from a ``RobotConfig``."""
        slots = [servo.ics_slot for servo in config.servos.values()]
        initial_angles: dict[int, float] = {}
        for servo in config.servos.values():
            hw_neutral = servo.neutral_deg + servo.trim_deg
            initial_angles[servo.ics_slot] = -hw_neutral if servo.reversed else hw_neutral
        return cls(
            servo_slots=slots,
            initial_angles=initial_angles,
            battery_volts=battery_volts,
            instant_move=instant_move,
            clock=clock,
        )

    @property
    def is_connected(self) -> bool:
        with self._lock:
            return self._connected

    @property
    def backend_name(self) -> str:
        return "simulation"

    @property
    def command_history(self) -> list[dict[str, Any]]:
        """Copy of recorded controller actions for test assertions."""
        with self._lock:
            return list(self._command_history)

    def connect(self) -> None:
        with self._lock:
            self._connected = True
            self._command_history.append({"action": "connect"})
            self._logger.info("Connected to MockController (%d servos)", len(self._servos))

    def disconnect(self) -> None:
        with self._lock:
            if self._connected:
                self._connected = False
                self._command_history.append({"action": "disconnect"})
                self._logger.info("Disconnected from MockController")

    def discover_servos(self) -> list[int]:
        with self._lock:
            self._ensure_ready()
            return sorted(self._servos.keys())

    def hold(self, servo_slots: Sequence[int]) -> None:
        with self._lock:
            self._ensure_ready()
            now = self._clock()
            slots = self._resolve_known_slots(servo_slots)
            for slot in slots:
                servo = self._servos[slot]
                servo.angle_deg = servo.current_angle(now)
                servo.target_deg = servo.angle_deg
                servo.move_end_time = 0.0
                servo.torque_enabled = True
            self._command_history.append({"action": "hold", "slots": slots})

    def free(self, servo_slots: Sequence[int]) -> None:
        with self._lock:
            self._ensure_ready()
            now = self._clock()
            slots = self._resolve_known_slots(servo_slots)
            for slot in slots:
                servo = self._servos[slot]
                servo.angle_deg = servo.current_angle(now)
                servo.target_deg = servo.angle_deg
                servo.move_end_time = 0.0
                servo.torque_enabled = False
            self._command_history.append({"action": "free", "slots": slots})

    def set_angles(self, targets: Mapping[int, float], duration_s: float) -> None:
        if duration_s < 0:
            raise ValueError(f"duration_s cannot be negative, got {duration_s}")
        with self._lock:
            self._ensure_ready()
            if not targets:
                return
            now = self._clock()
            effective_duration = 0.0 if self._instant_move else float(duration_s)

            resolved_targets: dict[int, float] = {}
            for slot, angle in targets.items():
                servo = self._get_servo(slot)
                if not (MIN_ANGLE_DEG <= angle <= MAX_ANGLE_DEG):
                    raise ValueError(
                        f"Angle {angle} deg for slot {slot} outside "
                        f"[{MIN_ANGLE_DEG}, {MAX_ANGLE_DEG}]"
                    )
                if not servo.torque_enabled:
                    raise ControllerError(
                        f"Cannot move servo slot {slot} while torque is OFF; call hold() first"
                    )
                resolved_targets[slot] = float(angle)

            for slot, target_deg in resolved_targets.items():
                servo = self._servos[slot]
                current = servo.current_angle(now)
                servo.start_angle_deg = current
                servo.target_deg = target_deg
                servo.move_start_time = now
                if effective_duration == 0.0:
                    servo.angle_deg = target_deg
                    servo.move_end_time = 0.0
                else:
                    servo.move_end_time = now + effective_duration

            self._command_history.append(
                {
                    "action": "set_angles",
                    "targets": dict(resolved_targets),
                    "duration_s": float(duration_s),
                }
            )

    def get_angles(self, servo_slots: Sequence[int] | None = None) -> dict[int, float]:
        with self._lock:
            self._ensure_ready()
            now = self._clock()
            slots = (
                sorted(self._servos.keys())
                if servo_slots is None
                else self._resolve_known_slots(servo_slots)
            )
            return {slot: self._servos[slot].current_angle(now) for slot in slots}

    def wait_interpolation(self, timeout_s: float | None = None) -> bool:
        with self._lock:
            self._ensure_ready()
            if self._instant_move:
                return True
            deadline = None if timeout_s is None else self._clock() + timeout_s

        while True:
            with self._lock:
                self._ensure_connected()
                now = self._clock()
                remaining = [
                    servo.move_end_time - now
                    for servo in self._servos.values()
                    if servo.is_moving(now)
                ]
                if not remaining:
                    return True
                if deadline is not None and now >= deadline:
                    return False
                sleep_for = min(max(remaining), 0.01)
                if deadline is not None:
                    sleep_for = min(sleep_for, max(0.0, deadline - now))
            time.sleep(sleep_for)

    def is_moving(self) -> bool:
        with self._lock:
            self._ensure_ready()
            now = self._clock()
            return any(servo.is_moving(now) for servo in self._servos.values())

    def set_servo_parameters(
        self,
        servo_slots: Sequence[int],
        *,
        speed: int | None = None,
        stretch: int | None = None,
    ) -> None:
        if speed is not None and not (1 <= speed <= 127):
            raise ValueError(f"speed must be in 1..127, got {speed}")
        if stretch is not None and not (1 <= stretch <= 127):
            raise ValueError(f"stretch must be in 1..127, got {stretch}")
        with self._lock:
            self._ensure_ready()
            slots = self._resolve_known_slots(servo_slots)
            for slot in slots:
                if speed is not None:
                    self._servos[slot].speed = speed
                if stretch is not None:
                    self._servos[slot].stretch = stretch
            self._command_history.append(
                {
                    "action": "set_servo_parameters",
                    "slots": slots,
                    "speed": speed,
                    "stretch": stretch,
                }
            )

    def read_adc_raw(self, channel: int) -> int:
        if not (MIN_ADC_CHANNEL <= channel <= MAX_ADC_CHANNEL):
            raise ValueError(
                f"ADC channel must be in {MIN_ADC_CHANNEL}..{MAX_ADC_CHANNEL}, got {channel}"
            )
        with self._lock:
            self._ensure_ready()
            return self._adc_raw[channel]

    def read_battery_voltage(self) -> float:
        raw = self.read_adc_raw(0)
        return raw * BATTERY_VOLTS_PER_COUNT

    def read_pio(self) -> int:
        with self._lock:
            self._ensure_ready()
            return self._pio_state

    def emergency_stop(self) -> None:
        with self._lock:
            if not self._connected:
                self._logger.warning("emergency_stop called while disconnected")
                return
            now = self._clock()
            for servo in self._servos.values():
                servo.angle_deg = servo.current_angle(now)
                servo.target_deg = servo.angle_deg
                servo.move_end_time = 0.0
                servo.torque_enabled = False
            self._command_history.append({"action": "emergency_stop"})
            self._logger.warning("MockController emergency stop executed: all servos freed")

    # -- Simulation test helpers --

    def get_servo_states(self) -> dict[int, ServoState]:
        """Return full simulated state snapshots keyed by ICS slot."""
        with self._lock:
            now = self._clock()
            return {
                slot: ServoState(
                    ics_slot=slot,
                    angle_deg=servo.current_angle(now),
                    target_deg=servo.target_deg,
                    torque_enabled=servo.torque_enabled,
                    moving=servo.is_moving(now),
                )
                for slot, servo in self._servos.items()
            }

    def set_adc_raw(self, channel: int, raw_value: int) -> None:
        """Set a simulated ADC channel count (0..1023)."""
        if not (MIN_ADC_CHANNEL <= channel <= MAX_ADC_CHANNEL):
            raise ValueError(
                f"ADC channel must be in {MIN_ADC_CHANNEL}..{MAX_ADC_CHANNEL}, got {channel}"
            )
        if not (0 <= raw_value <= 1023):
            raise ValueError(f"ADC raw value must be in 0..1023, got {raw_value}")
        with self._lock:
            self._adc_raw[channel] = int(raw_value)

    def set_battery_voltage(self, volts: float) -> None:
        """Set simulated AD0 battery voltage."""
        if volts < 0:
            raise ValueError(f"Battery voltage cannot be negative, got {volts}")
        counts = min(1023, round(volts / BATTERY_VOLTS_PER_COUNT))
        self.set_adc_raw(0, counts)

    def set_pio(self, bitmask: int) -> None:
        """Set simulated 10-bit PIO digital input bitmask."""
        if not (0 <= bitmask <= 0x3FF):
            raise ValueError(f"PIO bitmask must be in 0..0x3FF, got {bitmask:#x}")
        with self._lock:
            self._pio_state = bitmask

    def inject_timeout(self) -> None:
        """Cause the next controller operation to raise CommunicationTimeoutError."""
        with self._lock:
            self._timeout_next_call = True

    def simulate_disconnect(self) -> None:
        """Drop connection abruptly to test failure handling."""
        with self._lock:
            self._connected = False

    def _ensure_connected(self) -> None:
        if not self._connected:
            raise ControllerConnectionError("MockController is not connected")

    def _ensure_ready(self) -> None:
        self._ensure_connected()
        if self._timeout_next_call:
            self._timeout_next_call = False
            raise CommunicationTimeoutError("Simulated controller timeout")

    @staticmethod
    def _validate_slot(slot: int) -> None:
        if not (0 <= slot <= MAX_ICS_SERVO_SLOT):
            raise ValueError(f"ICS slot must be in 0..{MAX_ICS_SERVO_SLOT}, got {slot}")

    def _get_servo(self, slot: int) -> _MockServoSlot:
        self._validate_slot(slot)
        if slot not in self._servos:
            raise ControllerError(f"Servo slot {slot} is not present on MockController")
        return self._servos[slot]

    def _resolve_known_slots(self, servo_slots: Sequence[int]) -> list[int]:
        resolved: list[int] = []
        for slot in servo_slots:
            self._get_servo(slot)
            resolved.append(slot)
        return resolved
