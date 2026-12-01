"""Hardware-independent motion frames and composable motion sequences."""

from __future__ import annotations

import math
from collections.abc import Iterator, Mapping, Sequence
from dataclasses import dataclass
from types import MappingProxyType
from typing import TYPE_CHECKING, Any, Literal, overload

if TYPE_CHECKING:
    from khr4.control.motion_engine import MotionStatus

InterpolationMode = Literal["linear", "smoothstep", "cubic"]
VALID_INTERPOLATION_MODES: tuple[InterpolationMode, ...] = ("linear", "smoothstep", "cubic")


def _validate_non_negative_time(value: float, field_name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{field_name} must be numeric, got {value!r}")
    numeric = float(value)
    if not math.isfinite(numeric) or numeric < 0.0:
        raise ValueError(f"{field_name} must be finite and >= 0, got {value!r}")
    return numeric


def _validate_interpolation_mode(
    mode: InterpolationMode | None,
    *,
    allow_none: bool = False,
) -> InterpolationMode | None:
    if mode is None and allow_none:
        return None
    if mode not in VALID_INTERPOLATION_MODES:
        raise ValueError(
            f"Unsupported interpolation mode {mode!r}; expected one of {VALID_INTERPOLATION_MODES}"
        )
    return mode


@dataclass(frozen=True, slots=True)
class MotionFrame:
    """Single timed keyframe targeting one or more logical robot joints."""

    targets: Mapping[str, float]
    duration_s: float
    pause_s: float = 0.0
    interpolation: InterpolationMode | None = None
    label: str = ""

    def __post_init__(self) -> None:
        if not isinstance(self.targets, Mapping):
            raise ValueError(f"MotionFrame.targets must be a mapping, got {type(self.targets).__name__}")
        normalized: dict[str, float] = {}
        for joint_name, angle in self.targets.items():
            if not isinstance(joint_name, str) or not joint_name.strip():
                raise ValueError(f"Joint name must be a non-empty string, got {joint_name!r}")
            if isinstance(angle, bool) or not isinstance(angle, (int, float)):
                raise ValueError(
                    f"Target angle for joint {joint_name!r} must be numeric, got {angle!r}"
                )
            numeric_angle = float(angle)
            if not math.isfinite(numeric_angle):
                raise ValueError(
                    f"Target angle for joint {joint_name!r} must be finite, got {angle!r}"
                )
            normalized[joint_name] = numeric_angle

        object.__setattr__(self, "targets", MappingProxyType(normalized))
        object.__setattr__(
            self,
            "duration_s",
            _validate_non_negative_time(self.duration_s, "duration_s"),
        )
        object.__setattr__(
            self,
            "pause_s",
            _validate_non_negative_time(self.pause_s, "pause_s"),
        )
        _validate_interpolation_mode(self.interpolation, allow_none=True)

    @property
    def total_time_s(self) -> float:
        """Total frame duration including post-move pause."""
        return self.duration_s + self.pause_s


@dataclass(frozen=True, slots=True)
class MotionSequence:
    """Reusable, composable sequence of :class:`MotionFrame` waypoints."""

    name: str
    frames: Sequence[MotionFrame]
    interpolation: InterpolationMode = "smoothstep"
    description: str = ""

    def __post_init__(self) -> None:
        if not isinstance(self.name, str) or not self.name.strip():
            raise ValueError(f"MotionSequence.name must be non-empty, got {self.name!r}")
        _validate_interpolation_mode(self.interpolation, allow_none=False)
        frame_tuple = tuple(self.frames)
        for index, frame in enumerate(frame_tuple):
            if not isinstance(frame, MotionFrame):
                raise ValueError(
                    f"MotionSequence.frames[{index}] must be a MotionFrame, got {type(frame).__name__}"
                )
        object.__setattr__(self, "frames", frame_tuple)

    @property
    def total_duration_s(self) -> float:
        """Total duration across all frames and pauses in seconds."""
        return sum(frame.total_time_s for frame in self.frames)

    @property
    def joint_names(self) -> frozenset[str]:
        """Set of all logical joint names referenced by frames in this sequence."""
        return frozenset(name for frame in self.frames for name in frame.targets)

    def __len__(self) -> int:
        return len(self.frames)

    def __iter__(self) -> Iterator[MotionFrame]:
        return iter(self.frames)

    @overload
    def __getitem__(self, index: int) -> MotionFrame: ...

    @overload
    def __getitem__(self, index: slice) -> tuple[MotionFrame, ...]: ...

    def __getitem__(self, index: int | slice) -> MotionFrame | tuple[MotionFrame, ...]:
        return self.frames[index]

    def then(
        self,
        other: MotionSequence | MotionFrame,
        *,
        name: str | None = None,
        interpolation: InterpolationMode | None = None,
    ) -> MotionSequence:
        """Return a new sequence appending ``other`` after this sequence."""
        if isinstance(other, MotionFrame):
            combined_frames = self.frames + (other,)
            default_name = f"{self.name}+frame"
        elif isinstance(other, MotionSequence):
            combined_frames = self.frames + other.frames
            default_name = f"{self.name}+{other.name}"
        else:
            raise TypeError(
                f"Can only compose MotionSequence with MotionSequence or MotionFrame, got {type(other).__name__}"
            )
        return MotionSequence(
            name=name or default_name,
            frames=combined_frames,
            interpolation=interpolation or self.interpolation,
            description=self.description,
        )

    def __add__(self, other: MotionSequence | MotionFrame) -> MotionSequence:
        if not isinstance(other, (MotionSequence, MotionFrame)):
            return NotImplemented
        return self.then(other)

    def repeat(self, count: int, *, name: str | None = None) -> MotionSequence:
        """Return a new sequence repeating all frames ``count`` times."""
        if isinstance(count, bool) or not isinstance(count, int) or count < 0:
            raise ValueError(f"repeat count must be a non-negative integer, got {count!r}")
        return MotionSequence(
            name=name or f"{self.name}x{count}",
            frames=self.frames * count,
            interpolation=self.interpolation,
            description=self.description,
        )

    def reversed(self, *, name: str | None = None) -> MotionSequence:
        """Return a new sequence with frame order reversed."""
        return MotionSequence(
            name=name or f"{self.name}_reversed",
            frames=tuple(reversed(self.frames)),
            interpolation=self.interpolation,
            description=self.description,
        )

    def scaled(self, factor: float, *, name: str | None = None) -> MotionSequence:
        """Return a new sequence with durations and pauses multiplied by ``factor``."""
        if isinstance(factor, bool) or not isinstance(factor, (int, float)):
            raise ValueError(f"Time scale factor must be numeric, got {factor!r}")
        scale = float(factor)
        if not math.isfinite(scale) or scale <= 0.0:
            raise ValueError(f"Time scale factor must be finite and > 0, got {factor!r}")

        scaled_frames = tuple(
            MotionFrame(
                targets=frame.targets,
                duration_s=frame.duration_s * scale,
                pause_s=frame.pause_s * scale,
                interpolation=frame.interpolation,
                label=frame.label,
            )
            for frame in self.frames
        )
        return MotionSequence(
            name=name or f"{self.name}_scaled",
            frames=scaled_frames,
            interpolation=self.interpolation,
            description=self.description,
        )

    def execute(
        self,
        robot: Any,
        *,
        interpolation: InterpolationMode | None = None,
    ) -> MotionStatus:
        """Execute this sequence on a :class:`~khr4.control.robot.Robot` instance."""
        return robot.execute(self, interpolation=interpolation)
