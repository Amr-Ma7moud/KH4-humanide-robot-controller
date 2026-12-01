"""Safe neutral / ready standing posture definition (pure data, no auto-execution)."""

from __future__ import annotations

from collections.abc import Mapping

from khr4.config import RobotConfig
from khr4.control.motion_sequence import InterpolationMode, MotionFrame, MotionSequence

DEFAULT_STAND_POSE: dict[str, float] = {
    "head_pan": 0.0,
    "right_shoulder_pitch": 0.0,
    "right_shoulder_roll": 0.0,
    "right_elbow": 0.0,
    "left_shoulder_pitch": 0.0,
    "left_shoulder_roll": 0.0,
    "left_elbow": 0.0,
    "right_hip_pitch": 0.0,
    "left_hip_pitch": 0.0,
}


def build_stand_sequence(
    target_source: RobotConfig | Mapping[str, float] | None = None,
    *,
    duration_s: float = 0.8,
    pause_s: float = 0.1,
    interpolation: InterpolationMode = "smoothstep",
    name: str = "stand",
) -> MotionSequence:
    """Build a conservative neutral/ready standing posture sequence.

    Args:
        target_source: Optional :class:`RobotConfig` (uses each servo's
            ``neutral_deg``) or explicit ``{joint_name: angle_deg}`` mapping.
            Defaults to :data:`DEFAULT_STAND_POSE`.
        duration_s: Interpolation duration to reach the neutral posture.
        pause_s: Optional settling pause after reaching neutral.
        interpolation: Trajectory interpolation mode.
        name: Name assigned to the resulting :class:`MotionSequence`.
    """
    if isinstance(target_source, RobotConfig):
        targets = {
            joint_name: servo.neutral_deg
            for joint_name, servo in target_source.servos.items()
        }
    elif target_source is not None:
        targets = dict(target_source)
    else:
        targets = dict(DEFAULT_STAND_POSE)

    return MotionSequence(
        name=name,
        description="Move configured joints smoothly to safe neutral posture.",
        interpolation=interpolation,
        frames=(
            MotionFrame(
                targets=targets,
                duration_s=duration_s,
                pause_s=pause_s,
                label="neutral_ready",
            ),
        ),
    )


stand: MotionSequence = build_stand_sequence()
