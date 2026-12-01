"""Tests for cross-platform Kondo USB serial port discovery."""

from dataclasses import dataclass

import pytest

from khr4.exceptions import ControllerConnectionError
from khr4.hardware import port_discovery


@dataclass
class _FakePortInfo:
    device: str
    description: str = ""
    hwid: str = ""
    vid: int | None = None
    pid: int | None = None
    serial_number: str | None = None
    manufacturer: str | None = None


def test_discover_kondo_ports_filters_and_prioritizes_dual_usb(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    fake_ports = [
        _FakePortInfo(device="COM1", description="Standard COM", vid=0x1234, pid=0x0001),
        _FakePortInfo(
            device="/dev/ttyUSB1",
            description="Kondo Single",
            vid=0x165C,
            pid=0x0007,
        ),
        _FakePortInfo(
            device="COM4",
            description="Kondo Dual",
            vid=0x165C,
            pid=0x0008,
        ),
    ]
    monkeypatch.setattr(port_discovery.list_ports, "comports", lambda: fake_ports)

    found = port_discovery.discover_kondo_ports()
    assert [p.device for p in found] == ["COM4", "/dev/ttyUSB1"]
    assert found[0].adapter_model == "Kondo Dual USB Adapter HS"
    assert found[1].adapter_model == "Kondo Serial USB Adapter HS"


def test_resolve_serial_port_prefers_explicit_port(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(port_discovery.list_ports, "comports", lambda: [])
    assert port_discovery.resolve_serial_port("COM3") == "COM3"
    assert port_discovery.resolve_serial_port("/dev/ttyUSB0") == "/dev/ttyUSB0"


def test_resolve_serial_port_auto_detects_or_raises(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(
        port_discovery.list_ports,
        "comports",
        lambda: [_FakePortInfo(device="/dev/ttyUSB0", vid=0x165C, pid=0x0008)],
    )
    assert port_discovery.resolve_serial_port(None, auto_detect=True) == "/dev/ttyUSB0"

    monkeypatch.setattr(port_discovery.list_ports, "comports", lambda: [])
    with pytest.raises(ControllerConnectionError, match="No Kondo USB serial adapter"):
        port_discovery.resolve_serial_port(None, auto_detect=True)


def test_resolve_serial_port_rejects_disabled_auto_detect_without_port() -> None:
    with pytest.raises(ControllerConnectionError, match="auto_detect is disabled"):
        port_discovery.resolve_serial_port(None, auto_detect=False)


def test_port_discovery_unknown_pid_blank_port_and_multiple_ports(
    monkeypatch: pytest.MonkeyPatch,
    caplog: pytest.LogCaptureFixture,
) -> None:
    import logging

    unknown = port_discovery.DiscoveredPort(
        device="/dev/ttyUSB9",
        description="Unknown",
        hwid="",
        vid=0x165C,
        pid=0x9999,
    )
    assert unknown.adapter_model == "Unknown USB Serial Adapter"

    with pytest.raises(ControllerConnectionError, match="cannot be blank"):
        port_discovery.resolve_serial_port("   ")

    fake_ports = [
        _FakePortInfo(device="/dev/ttyUSB2", vid=0x165C, pid=0x9999),
        _FakePortInfo(device="/dev/ttyUSB0", vid=0x165C, pid=0x0008),
    ]
    monkeypatch.setattr(port_discovery.list_ports, "comports", lambda: fake_ports)
    with caplog.at_level(logging.WARNING, logger="khr4"):
        selected = port_discovery.resolve_serial_port(None, auto_detect=True)
    assert selected == "/dev/ttyUSB0"
    assert "Multiple Kondo USB adapters detected" in caplog.text
