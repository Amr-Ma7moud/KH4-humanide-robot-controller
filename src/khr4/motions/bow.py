"""Reusable conservative humanoid bow motion sequence."""

from __future__ import annotations

import math

from khr4.control.motion_sequence import InterpolationMode, MotionFrame, MotionSequence


def build_bow_sequence(
    *,
    bow_angle_deg: float = 25.0,
    hold_s: float = 0.6,
    interpolation: InterpolationMode = "smoothstep",
    name: str = "bow",
) -> MotionSequence:
    """Build a slow, conservative bow sequence returning cleanly to neutral.

    Args:
        bow_angle_deg: Forward hip pitch angle in degrees (``0 < angle <= 45``).
        hold_s: Pause duration at the bottom of the bow in seconds.
        interpolation: Trajectory interpolation mode.
        name: Name assigned to the resulting :class:`MotionSequence`.
    """
    if isinstance(bow_angle_deg, bool) or not isinstance(bow_angle_deg, (int, float)):
        raise ValueError(f"bow_angle_deg must be numeric, got {bow_angle_deg!r}")
    angle = float(bow_angle_deg)
    if not math.isfinite(angle) or not (0.0 < angle <= 45.0):
        raise ValueError(f"bow_angle_deg must be in (0, 45], got {bow_angle_deg!r}")

    if isinstance(hold_s, bool) or not isinstance(hold_s, (int, float)):
        raise ValueError(f"hold_s must be numeric, got {hold_s!r}")
    hold = float(hold_s)
    if not math.isfinite(hold) or hold < 0.0:
        raise ValueError(f"hold_s must be finite and >= 0, got {hold_s!r}")

    frames = (
        MotionFrame(
            targets={
                "head_pan": 0.0,
                "right_hip_pitch": angle,
                "left_hip_pitch": angle,
                "right_shoulder_pitch": -15.0,
                "left_shoulder_pitch": -15.0,
                "right_elbow": -15.0,
                "left_elbow": -15.0,
            },
            duration_s=0.9,
            pause_s=hold,
            label="bow_down",
        ),
        MotionFrame(
            targets={
                "head_pan": 0.0,
                "right_hip_pitch": 0.0,
                "left_hip_pitch": 0.0,
                "right_shoulder_pitch": 0.0,
                "left_shoulder_pitch": 0.0,
                "right_elbow": 0.0,
                "left_elbow": 0.0,
            },
            duration_s=0.9,
            pause_s=0.1,
            label="return_upright",
        ),
    )

    return MotionSequence(
        name=name,
        description="Conservative forward bow and smooth return to neutral posture.",
        interpolation=interpolation,
        frames=frames,
    )


bow: MotionSequence = build_bow_sequence()
