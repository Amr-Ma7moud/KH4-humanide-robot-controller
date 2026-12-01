"""Hardware communication layer and controller interfaces."""

from khr4.constants import deg_to_ics_position, ics_position_to_deg
from khr4.hardware.controller_interface import (
    ControllerInterface,
    ServoState,
    compute_ics_slot,
    split_ics_slot,
)
from khr4.hardware.port_discovery import (
    KONDO_DUAL_USB_PRODUCT_ID,
    KONDO_SINGLE_USB_PRODUCT_ID,
    KONDO_USB_VENDOR_ID,
    DiscoveredPort,
    discover_kondo_ports,
    resolve_serial_port,
)
from khr4.hardware.rcb4_controller import RCB4Controller
from khr4.hardware.servo import Servo

__all__ = [
    "ControllerInterface",
    "DiscoveredPort",
    "KONDO_DUAL_USB_PRODUCT_ID",
    "KONDO_SINGLE_USB_PRODUCT_ID",
    "KONDO_USB_VENDOR_ID",
    "RCB4Controller",
    "Servo",
    "ServoState",
    "compute_ics_slot",
    "deg_to_ics_position",
    "discover_kondo_ports",
    "ics_position_to_deg",
    "resolve_serial_port",
    "split_ics_slot",
]
