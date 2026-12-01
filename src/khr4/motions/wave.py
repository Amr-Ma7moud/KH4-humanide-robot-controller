"""Reusable right-arm wave motion sequence."""

from __future__ import annotations

from khr4.control.motion_sequence import InterpolationMode, MotionFrame, MotionSequence


def build_wave_sequence(
    *,
    cycles: int = 2,
    interpolation: InterpolationMode = "smoothstep",
    name: str = "wave",
) -> MotionSequence:
    """Build a smooth right-arm wave sequence returning cleanly to neutral.

    Args:
        cycles: Number of back-and-forth wave cycles (must be >= 1).
        interpolation: Trajectory interpolation mode.
        name: Name assigned to the resulting :class:`MotionSequence`.
    """
    if isinstance(cycles, bool) or not isinstance(cycles, int) or cycles < 1:
        raise ValueError(f"cycles must be an integer >= 1, got {cycles!r}")

    frames: list[MotionFrame] = [
        MotionFrame(
            targets={
                "head_pan": -15.0,
                "right_shoulder_pitch": 60.0,
                "right_shoulder_roll": 25.0,
                "right_elbow": -45.0,
            },
            duration_s=0.6,
            pause_s=0.1,
            label="raise_arm",
        )
    ]

    for cycle_idx in range(cycles):
        frames.append(
            MotionFrame(
                targets={
                    "right_shoulder_roll": 55.0,
                    "right_elbow": -65.0,
                },
                duration_s=0.35,
                label=f"wave_out_{cycle_idx + 1}",
            )
        )
        frames.append(
            MotionFrame(
                targets={
                    "right_shoulder_roll": 20.0,
                    "right_elbow": -35.0,
                },
                duration_s=0.35,
                pause_s=0.05 if cycle_idx == cycles - 1 else 0.0,
                label=f"wave_in_{cycle_idx + 1}",
            )
        )

    frames.append(
        MotionFrame(
            targets={
                "head_pan": 0.0,
                "right_shoulder_pitch": 0.0,
                "right_shoulder_roll": 0.0,
                "right_elbow": 0.0,
            },
            duration_s=0.6,
            pause_s=0.1,
            label="lower_arm",
        )
    )

    return MotionSequence(
        name=name,
        description="Raise right arm, wave smoothly, and return to neutral posture.",
        interpolation=interpolation,
        frames=tuple(frames),
    )


wave: MotionSequence = build_wave_sequence()
