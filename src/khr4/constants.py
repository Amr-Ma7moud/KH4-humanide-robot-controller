"""Shared hardware and protocol constants for Kondo RCB-4HV / KHR-3HV."""

from __future__ import annotations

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
