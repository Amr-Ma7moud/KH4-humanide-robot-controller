"""Cross-platform USB serial port discovery for Kondo RCB-4HV adapters."""

from __future__ import annotations

from dataclasses import dataclass

from serial.tools import list_ports

from khr4.exceptions import ControllerConnectionError
from khr4.utils.logging import get_logger

KONDO_USB_VENDOR_ID = 0x165C
KONDO_DUAL_USB_PRODUCT_ID = 0x0008  # Dual USB Adapter HS
KONDO_SINGLE_USB_PRODUCT_ID = 0x0007  # Older Serial USB Adapter HS
KNOWN_KONDO_PRODUCT_IDS: tuple[int, ...] = (
    KONDO_DUAL_USB_PRODUCT_ID,
    KONDO_SINGLE_USB_PRODUCT_ID,
)

_LOGGER = get_logger("hardware.port_discovery")


@dataclass(frozen=True, slots=True)
class DiscoveredPort:
    """Metadata for a detected Kondo USB-serial adapter port."""

    device: str
    description: str
    hwid: str
    vid: int | None
    pid: int | None
    serial_number: str | None = None
    manufacturer: str | None = None

    @property
    def adapter_model(self) -> str:
        """Human-readable guess of the Kondo USB adapter variant."""
        if self.pid == KONDO_DUAL_USB_PRODUCT_ID:
            return "Kondo Dual USB Adapter HS"
        if self.pid == KONDO_SINGLE_USB_PRODUCT_ID:
            return "Kondo Serial USB Adapter HS"
        return "Unknown USB Serial Adapter"


def discover_kondo_ports() -> list[DiscoveredPort]:
    """Scan system serial ports for Kondo USB adapters (VID ``0x165C``).

    Works across Linux (``/dev/ttyUSB*``) and Windows (``COMx``) using
    ``pyserial.tools.list_ports``. Results prefer Dual USB Adapter HS
    (``0x0008``) over older single adapters (``0x0007``), then sort by device name.
    """
    matches: list[DiscoveredPort] = []
    for info in list_ports.comports():
        if info.vid != KONDO_USB_VENDOR_ID:
            continue
        if info.pid is not None and info.pid not in KNOWN_KONDO_PRODUCT_IDS:
            _LOGGER.debug(
                "Found Kondo VID %#06x with unexpected PID %#06x on %s",
                info.vid,
                info.pid,
                info.device,
            )
        matches.append(
            DiscoveredPort(
                device=info.device,
                description=info.description or "",
                hwid=info.hwid or "",
                vid=info.vid,
                pid=info.pid,
                serial_number=getattr(info, "serial_number", None),
                manufacturer=getattr(info, "manufacturer", None),
            )
        )

    def _sort_key(port: DiscoveredPort) -> tuple[int, str]:
        pid_rank = 0 if port.pid == KONDO_DUAL_USB_PRODUCT_ID else 1
        return (pid_rank, port.device)

    matches.sort(key=_sort_key)
    return matches


def resolve_serial_port(
    configured_port: str | None,
    *,
    auto_detect: bool = True,
) -> str:
    """Resolve the serial port to open for the RCB-4HV controller.

    If ``configured_port`` is explicitly given, it is returned directly.
    Otherwise, when ``auto_detect`` is True, scans for a connected Kondo
    USB adapter.
    """
    if configured_port is not None:
        cleaned = configured_port.strip()
        if not cleaned:
            raise ControllerConnectionError("Configured serial port cannot be blank.")
        return cleaned

    if not auto_detect:
        raise ControllerConnectionError(
            "No serial port specified and auto_detect is disabled."
        )

    ports = discover_kondo_ports()
    if not ports:
        raise ControllerConnectionError(
            "No Kondo USB serial adapter (VID 0x165C) found. "
            "Check USB connection and adapter Serial mode switch. "
            "On Linux, ensure udev rules bind ftdi_sio and your user is in "
            "'uucp' (Arch) or 'dialout' (Ubuntu). "
            "On Windows, ensure Kondo's KO Driver is installed, or specify 'serial.port' manually."
        )

    if len(ports) > 1:
        port_list = ", ".join(f"{p.device} ({p.adapter_model})" for p in ports)
        _LOGGER.warning(
            "Multiple Kondo USB adapters detected (%s); selecting %s. "
            "Set 'serial.port' in config to choose explicitly.",
            port_list,
            ports[0].device,
        )
    else:
        _LOGGER.info(
            "Auto-detected %s on %s",
            ports[0].adapter_model,
            ports[0].device,
        )

    return ports[0].device
