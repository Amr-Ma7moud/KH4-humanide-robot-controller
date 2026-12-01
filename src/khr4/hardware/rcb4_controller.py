"""Hardware controller adapter wrapping ``rcb4.RCB4Interface``."""

from __future__ import annotations

import threading
from collections.abc import Callable, Mapping, Sequence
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
)
from khr4.hardware.port_discovery import resolve_serial_port
from khr4.utils.logging import get_logger

if TYPE_CHECKING:
    from khr4.config import RobotConfig, SerialSettings

ADC_RAM_BASE_ADDR = 0x0022
PIO_RAM_ADDR = 0x003A
BATTERY_VOLTS_PER_COUNT = 25.0 / 1024.0
MAX_RAM_READ_BYTES = 126  # Hardware limit: reads >126 bytes can hang RCB-4
DEFAULT_INITIAL_BAUDRATE = 115200


def _create_rcb4_interface() -> Any:
    """Lazily import and instantiate ``rcb4.RCB4Interface``."""
    try:
        from rcb4.rcb4interface import RCB4Interface
    except ImportError as exc:
        raise ControllerConnectionError(
            "The 'rcb4' package is required for hardware control. "
            "Install it with: pip install rcb4"
        ) from exc
    return RCB4Interface()


class RCB4Controller(ControllerInterface):
    """Real RCB-4HV hardware controller backed by ``rcb4.RCB4Interface``.

    This adapter translates ``khr4``'s hardware-agnostic ``ControllerInterface``
    calls into ``rcb4`` operations, adding cross-platform port discovery,
    explicit error translation, chunked RAM reads for ADC/PIO, and thread-safe
    access.
    """

    def __init__(
        self,
        serial_settings: SerialSettings | None = None,
        *,
        target_baudrate: int | None = None,
        flat_board: bool = True,
        interface_factory: Callable[[], Any] | None = None,
    ) -> None:
        if serial_settings is None:
            from khr4.config import SerialSettings

            serial_settings = SerialSettings()
        self._logger = get_logger("hardware.rcb4_controller")
        self._serial_settings = serial_settings
        self._target_baudrate = target_baudrate
        self._flat_board = flat_board
        self._interface_factory = interface_factory or _create_rcb4_interface
        self._lock = threading.RLock()
        self._interface: Any | None = None
        self._active_port: str | None = None

    @classmethod
    def from_config(
        cls,
        config: RobotConfig,
        *,
        target_baudrate: int | None = None,
        flat_board: bool = True,
        interface_factory: Callable[[], Any] | None = None,
    ) -> RCB4Controller:
        """Build an ``RCB4Controller`` from a ``RobotConfig``."""
        return cls(
            serial_settings=config.serial,
            target_baudrate=target_baudrate,
            flat_board=flat_board,
            interface_factory=interface_factory,
        )

    @property
    def is_connected(self) -> bool:
        with self._lock:
            if self._interface is None:
                return False
            try:
                return bool(self._interface.is_opened())
            except Exception:
                return False

    @property
    def backend_name(self) -> str:
        return "rcb4"

    @property
    def port(self) -> str | None:
        """The resolved serial port path/name currently or last opened."""
        with self._lock:
            return self._active_port

    def connect(self) -> None:
        with self._lock:
            if self.is_connected:
                return

            port = resolve_serial_port(
                self._serial_settings.port,
                auto_detect=self._serial_settings.auto_detect,
            )
            iface = self._interface_factory()

            initial_baud = self._serial_settings.baudrate
            target_baud = (
                self._target_baudrate
                if self._target_baudrate is not None
                else initial_baud
            )

            self._logger.info(
                "Connecting to RCB-4HV on %s (baud=%d, target_baud=%s, flat=%s)",
                port,
                initial_baud,
                target_baud,
                self._flat_board,
            )
            try:
                opened = iface.open(
                    port=port,
                    baudrate=initial_baud,
                    timeout=self._serial_settings.timeout_s,
                    target_baudrate=target_baud,
                    flat=self._flat_board,
                    servos=True,
                )
            except Exception as exc:
                self._safe_close(iface)
                raise ControllerConnectionError(
                    f"Failed to open RCB-4HV on {port} at {initial_baud} baud: {exc}"
                ) from exc

            if opened is False:
                self._safe_close(iface)
                raise ControllerConnectionError(
                    f"RCB-4HV did not acknowledge handshake on {port} at {initial_baud} baud. "
                    "Verify board power, adapter Serial mode, and baudrate."
                )

            self._interface = iface
            self._active_port = port
            self._logger.info("Connected to RCB-4HV on %s", port)

    def disconnect(self) -> None:
        with self._lock:
            if self._interface is not None:
                self._safe_close(self._interface)
                self._interface = None
                self._logger.info("Disconnected from RCB-4HV (%s)", self._active_port)

    def discover_servos(self) -> list[int]:
        with self._lock:
            iface = self._require_interface()
            try:
                ids = iface.search_servo_ids()
            except Exception as exc:
                raise self._translate_comm_error("discover_servos", exc) from exc
            return sorted(int(slot) for slot in ids)

    def hold(self, servo_slots: Sequence[int]) -> None:
        slots = self._validate_slots(servo_slots)
        if not slots:
            return
        with self._lock:
            iface = self._require_interface()
            try:
                iface.hold(slots)
            except Exception as exc:
                raise self._translate_comm_error("hold", exc) from exc

    def free(self, servo_slots: Sequence[int]) -> None:
        slots = self._validate_slots(servo_slots)
        if not slots:
            return
        with self._lock:
            iface = self._require_interface()
            try:
                iface.free(slots)
            except Exception as exc:
                raise self._translate_comm_error("free", exc) from exc

    def set_angles(self, targets: Mapping[int, float], duration_s: float) -> None:
        if duration_s < 0:
            raise ValueError(f"duration_s cannot be negative, got {duration_s}")
        if not targets:
            return

        slots = self._validate_slots(list(targets.keys()))
        angles: list[float] = []
        for slot in slots:
            angle = float(targets[slot])
            if not (MIN_ANGLE_DEG <= angle <= MAX_ANGLE_DEG):
                raise ValueError(
                    f"Angle {angle} deg for slot {slot} outside "
                    f"[{MIN_ANGLE_DEG}, {MAX_ANGLE_DEG}]"
                )
            angles.append(angle)

        with self._lock:
            iface = self._require_interface()
            try:
                if duration_s == 0:
                    moved = iface.angle_vector(av=angles, servo_ids=slots, velocity=1)
                else:
                    moved = iface.angle_vector(av=angles, servo_ids=slots, time=duration_s)
            except ValueError:
                raise
            except Exception as exc:
                raise self._translate_comm_error("set_angles", exc) from exc

            moved_set = {int(s) for s in (moved or [])}
            missing = [slot for slot in slots if slot not in moved_set]
            if missing:
                raise ControllerError(
                    f"Servos {missing} were not moved (ensure hold() was called first)."
                )

    def get_angles(self, servo_slots: Sequence[int] | None = None) -> dict[int, float]:
        with self._lock:
            iface = self._require_interface()
            if servo_slots is None:
                slots = self.discover_servos()
            else:
                slots = self._validate_slots(servo_slots)
            if not slots:
                return {}
            try:
                raw_angles = iface.angle_vector(servo_ids=slots)
            except Exception as exc:
                raise self._translate_comm_error("get_angles", exc) from exc

            if len(raw_angles) != len(slots):
                raise ControllerError(
                    f"Expected {len(slots)} angles from RCB-4, got {len(raw_angles)}"
                )
            return {slot: float(angle) for slot, angle in zip(slots, raw_angles)}

    def wait_interpolation(self, timeout_s: float | None = None) -> bool:
        with self._lock:
            iface = self._require_interface()
            try:
                return bool(iface.wait_interpolation(timeout=timeout_s))
            except Exception as exc:
                raise self._translate_comm_error("wait_interpolation", exc) from exc

    def is_moving(self) -> bool:
        with self._lock:
            iface = self._require_interface()
            try:
                moving_ids = iface.interpolating_servo_ids()
                return len(moving_ids) > 0
            except Exception as exc:
                raise self._translate_comm_error("is_moving", exc) from exc

    def set_servo_parameters(
        self,
        servo_slots: Sequence[int],
        *,
        speed: int | None = None,
        stretch: int | None = None,
    ) -> None:
        slots = self._validate_slots(servo_slots)
        if speed is not None and not (1 <= speed <= 127):
            raise ValueError(f"speed must be in 1..127, got {speed}")
        if stretch is not None and not (1 <= stretch <= 127):
            raise ValueError(f"stretch must be in 1..127, got {stretch}")
        if not slots or (speed is None and stretch is None):
            return

        with self._lock:
            iface = self._require_interface()
            try:
                if stretch is not None:
                    ok = iface.send_stretch(value=stretch, servo_ids=slots)
                    if not ok:
                        raise ControllerError("Failed to apply stretch parameter.")

                if speed is not None:
                    _, byte_list = iface.set_servo_parameters_command(
                        [speed] * len(slots),
                        servo_ids=slots,
                        servo_param_type="speed",
                    )
                    if not byte_list:
                        raise ControllerError("Empty ServoParam command for speed.")
                    reply = list(iface.serial_write(byte_list))
                    # CommandTypes.ServoParam = 0x12, ACK = 0x06
                    if reply != [0x12, 0x06]:
                        raise ControllerError(
                            f"Speed parameter not acknowledged: {bytes(reply).hex()}"
                        )
            except ControllerError:
                raise
            except Exception as exc:
                raise self._translate_comm_error("set_servo_parameters", exc) from exc

    def read_ram(self, address: int, size: int) -> bytes:
        """Read ``size`` bytes from RCB-4 RAM, chunked to ``<= 126`` bytes."""
        if address < 0:
            raise ValueError(f"RAM address cannot be negative, got {address:#x}")
        if size <= 0:
            raise ValueError(f"RAM read size must be positive, got {size}")

        with self._lock:
            iface = self._require_interface()
            chunks = bytearray()
            remaining = size
            cursor = address
            while remaining > 0:
                chunk_len = min(remaining, MAX_RAM_READ_BYTES)
                try:
                    data = bytes(iface.write_move_ram_to_com_command(cursor, chunk_len))
                except Exception as exc:
                    raise self._translate_comm_error("read_ram", exc) from exc
                if len(data) != chunk_len:
                    raise ControllerError(
                        f"RAM read at {cursor:#06x} expected {chunk_len} bytes, got {len(data)}"
                    )
                chunks.extend(data)
                cursor += chunk_len
                remaining -= chunk_len
            return bytes(chunks)

    def read_adc_raw(self, channel: int) -> int:
        if not (MIN_ADC_CHANNEL <= channel <= MAX_ADC_CHANNEL):
            raise ValueError(
                f"ADC channel must be in {MIN_ADC_CHANNEL}..{MAX_ADC_CHANNEL}, got {channel}"
            )
        addr = ADC_RAM_BASE_ADDR + (channel * 2)
        raw_bytes = self.read_ram(addr, 2)
        return int.from_bytes(raw_bytes, byteorder="little", signed=False)

    def read_battery_voltage(self) -> float:
        return self.read_adc_raw(0) * BATTERY_VOLTS_PER_COUNT

    def read_pio(self) -> int:
        raw_bytes = self.read_ram(PIO_RAM_ADDR, 2)
        return int.from_bytes(raw_bytes, byteorder="little", signed=False) & 0x3FF

    def emergency_stop(self) -> None:
        with self._lock:
            if not self.is_connected or self._interface is None:
                self._logger.warning("emergency_stop called while disconnected")
                return
            iface = self._interface
            try:
                slots = [int(s) for s in iface.search_servo_ids()]
                if slots:
                    iface.free(slots)
            except Exception as exc:
                self._logger.error("Failed to free servos during emergency_stop: %s", exc)
            try:
                iface.stop_rom_program()
            except Exception as exc:
                self._logger.debug("stop_rom_program during emergency_stop failed: %s", exc)
            self._logger.warning("RCB4Controller emergency stop executed")

    def _require_interface(self) -> Any:
        if self._interface is None or not self.is_connected:
            raise ControllerConnectionError("RCB4Controller is not connected")
        return self._interface

    @staticmethod
    def _validate_slots(servo_slots: Sequence[int]) -> list[int]:
        validated: list[int] = []
        for slot in servo_slots:
            if not (0 <= slot <= MAX_ICS_SERVO_SLOT):
                raise ValueError(
                    f"ICS slot must be in 0..{MAX_ICS_SERVO_SLOT}, got {slot}"
                )
            validated.append(int(slot))
        return validated

    @staticmethod
    def _safe_close(iface: Any) -> None:
        try:
            iface.close()
        except Exception:
            pass

    @staticmethod
    def _translate_comm_error(operation: str, exc: Exception) -> ControllerError:
        exc_name = type(exc).__name__
        if "Timeout" in exc_name or isinstance(exc, TimeoutError):
            return CommunicationTimeoutError(f"RCB-4 {operation} timed out: {exc}")
        if "SerialException" in exc_name or isinstance(exc, OSError):
            return ControllerConnectionError(
                f"RCB-4 serial error during {operation}: {exc}"
            )
        return ControllerError(f"RCB-4 error during {operation}: {exc}")
