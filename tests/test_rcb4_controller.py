"""Unit tests for RCB4Controller wrapping a mocked RCB4Interface."""

from __future__ import annotations

from typing import Any

import pytest

from khr4.config import RobotConfig, SerialSettings
from khr4.exceptions import (
    CommunicationTimeoutError,
    ControllerConnectionError,
    ControllerError,
)
from khr4.hardware import port_discovery
from khr4.hardware.rcb4_controller import (
    ADC_RAM_BASE_ADDR,
    BATTERY_VOLTS_PER_COUNT,
    MAX_RAM_READ_BYTES,
    PIO_RAM_ADDR,
    RCB4Controller,
)


class FakeRCB4Interface:
    """Test double matching the verified ``rcb4-0.2.5`` RCB4Interface API."""

    def __init__(self) -> None:
        self.opened = False
        self.open_result: bool = True
        self.open_exception: Exception | None = None
        self.open_calls: list[dict[str, Any]] = []
        self.servo_ids = [2, 0, 4]
        self.held: set[int] = set()
        self.angles: dict[int, float] = {0: 0.0, 2: 0.0, 4: 0.0}
        self.moving_ids: list[int] = []
        self.ram: dict[int, int] = {}
        self.ram_reads: list[tuple[int, int]] = []
        self.stretch_calls: list[tuple[int, list[int]]] = []
        self.serial_writes: list[list[int]] = []
        self.speed_ack: list[int] = [0x12, 0x06]
        self.rom_stopped = False
        self.next_error: Exception | None = None

    def open(self, **kwargs: Any) -> bool:
        self.open_calls.append(kwargs)
        if self.open_exception is not None:
            raise self.open_exception
        if self.open_result:
            self.opened = True
        return self.open_result

    def close(self) -> None:
        self.opened = False

    def is_opened(self) -> bool:
        return self.opened

    def search_servo_ids(self) -> list[int]:
        self._maybe_raise()
        return list(self.servo_ids)

    def hold(self, servo_ids: list[int] | None = None) -> list[int]:
        self._maybe_raise()
        ids = list(servo_ids if servo_ids is not None else self.servo_ids)
        self.held.update(ids)
        return ids

    def free(self, servo_ids: list[int] | None = None) -> list[int]:
        self._maybe_raise()
        ids = list(servo_ids if servo_ids is not None else self.servo_ids)
        self.held.difference_update(ids)
        return ids

    def angle_vector(
        self,
        av: list[float] | None = None,
        servo_ids: list[int] | None = None,
        velocity: int = 127,
        time: float | None = None,
    ) -> list[int] | list[float]:
        self._maybe_raise()
        ids = list(servo_ids if servo_ids is not None else self.servo_ids)
        if av is None:
            return [self.angles[i] for i in ids]
        moved: list[int] = []
        for slot, val in zip(ids, av):
            if slot in self.held:
                self.angles[slot] = float(val)
                moved.append(slot)
        return moved

    def wait_interpolation(
        self, servo_ids: list[int] | None = None, timeout: float | None = None
    ) -> bool:
        self._maybe_raise()
        return len(self.moving_ids) == 0

    def interpolating_servo_ids(self, servo_ids: list[int] | None = None) -> list[int]:
        self._maybe_raise()
        return list(self.moving_ids)

    def send_stretch(self, value: int, servo_ids: list[int] | None = None) -> bool:
        self._maybe_raise()
        ids = list(servo_ids or [])
        self.stretch_calls.append((value, ids))
        return True

    def set_servo_parameters_command(
        self,
        values: list[int],
        servo_ids: list[int] | None = None,
        servo_param_type: str = "stretch",
    ) -> tuple[int, list[int]]:
        return (4, [0x0A, 0x12, 0, 0, 0, 0, 0, 0x02, *values, 0x00])

    def serial_write(self, byte_list: list[int]) -> list[int]:
        self._maybe_raise()
        self.serial_writes.append(list(byte_list))
        return list(self.speed_ack)

    def write_move_ram_to_com_command(self, src_addr: int, src_data_size: int) -> list[int]:
        self._maybe_raise()
        self.ram_reads.append((src_addr, src_data_size))
        return [self.ram.get(src_addr + i, 0) for i in range(src_data_size)]

    def stop_rom_program(self) -> bool:
        self.rom_stopped = True
        return True

    def _maybe_raise(self) -> None:
        if self.next_error is not None:
            err = self.next_error
            self.next_error = None
            raise err


def _make_controller(
    fake_iface: FakeRCB4Interface,
    *,
    port: str | None = "/dev/ttyUSB0",
) -> RCB4Controller:
    return RCB4Controller(
        SerialSettings(port=port, baudrate=115200, timeout_s=0.1),
        interface_factory=lambda: fake_iface,
    )


def test_connect_and_disconnect_lifecycle() -> None:
    fake = FakeRCB4Interface()
    ctrl = _make_controller(fake, port="COM3")

    with ctrl:
        assert ctrl.is_connected is True
        assert ctrl.port == "COM3"
        assert ctrl.backend_name == "rcb4"
        assert fake.open_calls[0]["port"] == "COM3"
        assert fake.open_calls[0]["baudrate"] == 115200
        assert fake.open_calls[0]["flat"] is True

    assert ctrl.is_connected is False


def test_connect_raises_when_handshake_returns_false() -> None:
    fake = FakeRCB4Interface()
    fake.open_result = False
    ctrl = _make_controller(fake, port="/dev/ttyUSB0")

    with pytest.raises(ControllerConnectionError, match="did not acknowledge"):
        ctrl.connect()
    assert ctrl.is_connected is False


def test_auto_discovery_used_when_port_is_none(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    fake = FakeRCB4Interface()
    monkeypatch.setattr(
        port_discovery,
        "resolve_serial_port",
        lambda configured_port, auto_detect=True: "COM7",
    )
    # Also patch the imported reference inside rcb4_controller
    monkeypatch.setattr(
        "khr4.hardware.rcb4_controller.resolve_serial_port",
        lambda configured_port, auto_detect=True: "COM7",
    )
    ctrl = RCB4Controller.from_config(
        RobotConfig(),
        interface_factory=lambda: fake,
    )
    ctrl.connect()
    assert ctrl.port == "COM7"
    ctrl.disconnect()


def test_servo_motion_and_feedback() -> None:
    fake = FakeRCB4Interface()
    ctrl = _make_controller(fake)
    with ctrl:
        assert ctrl.discover_servos() == [0, 2, 4]

        # Moving unheld servo raises ControllerError
        with pytest.raises(ControllerError, match="hold\\(\\)"):
            ctrl.set_angles({0: 20.0}, duration_s=0.5)

        ctrl.hold([0, 2])
        ctrl.set_angles({0: 25.5, 2: -10.0}, duration_s=0.5)
        assert ctrl.get_angles([0, 2]) == pytest.approx({0: 25.5, 2: -10.0})

        ctrl.set_angles({0: 0.0}, duration_s=0.0)
        assert ctrl.get_angles([0]) == pytest.approx({0: 0.0})

        fake.moving_ids = [0]
        assert ctrl.is_moving() is True
        assert ctrl.wait_interpolation(timeout_s=0.1) is False
        fake.moving_ids = []
        assert ctrl.is_moving() is False
        assert ctrl.wait_interpolation(timeout_s=0.1) is True


def test_set_servo_parameters_stretch_and_speed() -> None:
    fake = FakeRCB4Interface()
    ctrl = _make_controller(fake)
    with ctrl:
        ctrl.set_servo_parameters([0, 2], speed=45, stretch=70)
        assert fake.stretch_calls == [(70, [0, 2])]
        assert len(fake.serial_writes) == 1

        fake.speed_ack = [0x12, 0x15]  # NAK
        with pytest.raises(ControllerError, match="not acknowledged"):
            ctrl.set_servo_parameters([0], speed=45)


def test_ram_reads_chunk_at_126_bytes_and_parse_adc_pio() -> None:
    fake = FakeRCB4Interface()
    # Set AD0 (battery) to 410 -> 410 * (25 / 1024) = ~10.01 V
    fake.ram[ADC_RAM_BASE_ADDR] = 410 & 0xFF
    fake.ram[ADC_RAM_BASE_ADDR + 1] = (410 >> 8) & 0xFF
    # Set AD2 to 515
    fake.ram[ADC_RAM_BASE_ADDR + 4] = 515 & 0xFF
    fake.ram[ADC_RAM_BASE_ADDR + 5] = (515 >> 8) & 0xFF
    # Set PIO to 0b10_0101_0011 (masked to 10 bits)
    fake.ram[PIO_RAM_ADDR] = 0b0101_0011
    fake.ram[PIO_RAM_ADDR + 1] = 0b0000_0010

    ctrl = _make_controller(fake)
    with ctrl:
        assert ctrl.read_adc_raw(0) == 410
        assert ctrl.read_adc_raw(2) == 515
        assert ctrl.read_battery_voltage() == pytest.approx(410 * BATTERY_VOLTS_PER_COUNT)
        assert ctrl.read_pio() == 0b10_0101_0011

        fake.ram_reads.clear()
        payload = ctrl.read_ram(0x0090, 200)
        assert len(payload) == 200
        assert fake.ram_reads == [
            (0x0090, MAX_RAM_READ_BYTES),
            (0x0090 + MAX_RAM_READ_BYTES, 200 - MAX_RAM_READ_BYTES),
        ]


def test_emergency_stop_frees_servos_and_stops_rom() -> None:
    fake = FakeRCB4Interface()
    ctrl = _make_controller(fake)
    with ctrl:
        ctrl.hold([0, 2, 4])
        ctrl.emergency_stop()
        assert fake.held == set()
        assert fake.rom_stopped is True


def test_translates_timeout_and_serial_errors() -> None:
    fake = FakeRCB4Interface()
    ctrl = _make_controller(fake)
    with ctrl:
        fake.next_error = TimeoutError("timed out")
        with pytest.raises(CommunicationTimeoutError):
            ctrl.get_angles([0])

        fake.next_error = OSError("device disconnected")
        with pytest.raises(ControllerConnectionError):
            ctrl.discover_servos()
