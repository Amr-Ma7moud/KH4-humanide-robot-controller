"""Hardware-independent trajectory interpolation and timed motion execution."""

from __future__ import annotations

import math
import threading
import time
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from typing import Literal

from khr4.control.motion_sequence import (
    VALID_INTERPOLATION_MODES,
    InterpolationMode,
    MotionFrame,
    MotionSequence,
)
from khr4.exceptions import ControllerConnectionError, MotionCancelledError, SafetyError
from khr4.hardware.controller_interface import ControllerInterface
from khr4.hardware.servo import Servo
from khr4.safety.safety_manager import SafetyManager
from khr4.utils.logging import get_logger

MIN_STEP_INTERVAL_S = 0.015  # Respects RCB-4HV 15 ms default board cycle
DEFAULT_STEP_INTERVAL_S = 0.020  # Safe 50 Hz waypoint cadence (>= 15-20 ms)

MotionState = Literal["idle", "running", "completed", "cancelled", "failed"]


@dataclass(frozen=True, slots=True)
class MotionStatus:
    """Thread-safe snapshot of :class:`MotionEngine` execution state."""

    state: MotionState = "idle"
    sequence_name: str | None = None
    current_frame_index: int = 0
    total_frames: int = 0
    current_step: int = 0
    total_steps: int = 0
    progress: float = 0.0
    error: str | None = None
    cancelled: bool = False


def cubic_hermite(
    start: float,
    end: float,
    t: float,
    start_velocity: float = 0.0,
    end_velocity: float = 0.0,
) -> float:
    """Evaluate a cubic Hermite spline on ``u = clamp(t, 0, 1)``."""
    u = _clamp_unit_t(t)
    u2 = u * u
    u3 = u2 * u
    h00 = 2.0 * u3 - 3.0 * u2 + 1.0
    h10 = u3 - 2.0 * u2 + u
    h01 = -2.0 * u3 + 3.0 * u2
    h11 = u3 - u2
    return h00 * start + h10 * start_velocity + h01 * end + h11 * end_velocity


def interpolation_factor(t: float, mode: InterpolationMode = "smoothstep") -> float:
    """Compute normalized interpolation progress ``s(t)`` in ``[0, 1]``."""
    u = _clamp_unit_t(t)
    if mode == "linear":
        return u
    if mode == "smoothstep":
        return u * u * (3.0 - 2.0 * u)
    if mode == "cubic":
        return cubic_hermite(0.0, 1.0, u, start_velocity=0.0, end_velocity=0.0)
    raise ValueError(
        f"Unsupported interpolation mode {mode!r}; expected one of {VALID_INTERPOLATION_MODES}"
    )


def interpolate_value(
    start: float,
    end: float,
    t: float,
    mode: InterpolationMode = "smoothstep",
) -> float:
    """Interpolate from ``start`` to ``end`` at normalized time ``t`` in ``[0, 1]``."""
    factor = interpolation_factor(t, mode)
    return float(start) + (float(end) - float(start)) * factor


def _clamp_unit_t(t: float) -> float:
    if isinstance(t, bool) or not isinstance(t, (int, float)):
        raise ValueError(f"Interpolation parameter t must be numeric, got {t!r}")
    numeric = float(t)
    if not math.isfinite(numeric):
        raise ValueError(f"Interpolation parameter t must be finite, got {t!r}")
    return min(1.0, max(0.0, numeric))


class MotionEngine:
    """Executes :class:`MotionSequence` trajectories safely over :class:`ControllerInterface`.

    Generates timed waypoints respecting the RCB-4HV board cycle (>= 15-20 ms),
    supports ``linear``, ``smoothstep``, and zero-velocity ``cubic``
    interpolation, validates every frame through :class:`SafetyManager`, and
    provides thread-safe cancellation and execution status snapshots.
    """

    def __init__(
        self,
        controller: ControllerInterface,
        servos: Mapping[str, Servo],
        safety: SafetyManager,
        *,
        default_interpolation: InterpolationMode = "smoothstep",
        step_interval_s: float = DEFAULT_STEP_INTERVAL_S,
        clock: Callable[[], float] | None = None,
        sleep_fn: Callable[[float], None] | None = None,
    ) -> None:
        if default_interpolation not in VALID_INTERPOLATION_MODES:
            raise ValueError(
                f"Unsupported default_interpolation {default_interpolation!r}; "
                f"expected one of {VALID_INTERPOLATION_MODES}"
            )
        if isinstance(step_interval_s, bool) or not isinstance(step_interval_s, (int, float)):
            raise ValueError(f"step_interval_s must be numeric, got {step_interval_s!r}")
        step_interval = float(step_interval_s)
        if not math.isfinite(step_interval) or step_interval < MIN_STEP_INTERVAL_S:
            raise ValueError(
                f"step_interval_s must be finite and >= {MIN_STEP_INTERVAL_S:.3f} s "
                f"to respect RCB-4HV cycle timing, got {step_interval_s!r}"
            )

        self._controller = controller
        self._servos = dict(servos)
        self._safety = safety
        self._default_interpolation: InterpolationMode = default_interpolation
        self._step_interval_s = step_interval
        self._clock = clock or time.monotonic
        self._custom_sleep = sleep_fn
        self._logger = get_logger("control.motion_engine")

        self._run_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._cancel_event = threading.Event()
        self._status = MotionStatus()

        self._safety.register_cancel_callback(self.cancel)

    @property
    def step_interval_s(self) -> float:
        return self._step_interval_s

    @property
    def default_interpolation(self) -> InterpolationMode:
        return self._default_interpolation

    @property
    def status(self) -> MotionStatus:
        """Return a thread-safe snapshot of current or last motion status."""
        with self._state_lock:
            return self._status

    @property
    def is_running(self) -> bool:
        """Return True if a motion sequence is currently executing."""
        with self._state_lock:
            return self._status.state == "running"

    def cancel(self) -> None:
        """Request thread-safe cancellation of any active motion sequence."""
        self._cancel_event.set()
        self._logger.warning("Motion cancellation requested")

    def execute(
        self,
        sequence: MotionSequence,
        *,
        interpolation: InterpolationMode | None = None,
    ) -> MotionStatus:
        """Validate and execute ``sequence`` synchronously, returning final status."""
        if interpolation is not None and interpolation not in VALID_INTERPOLATION_MODES:
            raise ValueError(
                f"Unsupported interpolation mode {interpolation!r}; "
                f"expected one of {VALID_INTERPOLATION_MODES}"
            )

        if not self._run_lock.acquire(blocking=False):
            raise SafetyError("Another motion sequence is already running.")

        try:
            self._cancel_event.clear()
            return self._execute_locked(sequence, interpolation=interpolation)
        finally:
            self._run_lock.release()

    def _execute_locked(
        self,
        sequence: MotionSequence,
        *,
        interpolation: InterpolationMode | None,
    ) -> MotionStatus:
        joint_names = sorted(sequence.joint_names)
        frame_step_counts = [self._steps_for_frame(frame) for frame in sequence.frames]
        total_frames = len(sequence.frames)
        total_steps = sum(frame_step_counts)

        self._set_status(
            MotionStatus(
                state="running",
                sequence_name=sequence.name,
                current_frame_index=0,
                total_frames=total_frames,
                current_step=0,
                total_steps=total_steps,
                progress=0.0,
            )
        )

        try:
            self._safety.assert_motion_allowed(joint_names)
            for frame in sequence.frames:
                self._safety.validate_targets(frame.targets)

            if total_frames == 0:
                completed = MotionStatus(
                    state="completed",
                    sequence_name=sequence.name,
                    current_frame_index=0,
                    total_frames=0,
                    current_step=0,
                    total_steps=0,
                    progress=1.0,
                )
                self._set_status(completed)
                return completed

            current_logical = self._read_logical_angles(joint_names)
            completed_steps = 0
            had_target_moves = False

            for frame_idx, (frame, num_steps) in enumerate(
                zip(sequence.frames, frame_step_counts)
            ):
                self._check_cancelled(sequence.name)
                mode = (
                    interpolation
                    or frame.interpolation
                    or sequence.interpolation
                    or self._default_interpolation
                )

                if frame.targets:
                    had_target_moves = True
                    completed_steps = self._execute_frame_targets(
                        sequence_name=sequence.name,
                        frame=frame,
                        frame_idx=frame_idx,
                        total_frames=total_frames,
                        num_steps=num_steps,
                        completed_steps=completed_steps,
                        total_steps=total_steps,
                        mode=mode,
                        current_logical=current_logical,
                    )
                elif frame.duration_s > 0.0:
                    self._update_progress(
                        sequence.name, frame_idx, total_frames, completed_steps, total_steps
                    )
                    self._wait_or_cancel(frame.duration_s, sequence.name)

                if frame.pause_s > 0.0:
                    self._wait_or_cancel(frame.pause_s, sequence.name)

            if had_target_moves:
                if self._custom_sleep is None:
                    self._controller.wait_interpolation(
                        timeout_s=max(1.0, self._step_interval_s * 4.0)
                    )
                elif self._controller.is_moving():
                    # Advance injected virtual clock past 1-ULP float rounding if still moving.
                    self._wait_or_cancel(1e-9, sequence.name)
            self._check_cancelled(sequence.name)

            completed = MotionStatus(
                state="completed",
                sequence_name=sequence.name,
                current_frame_index=total_frames,
                total_frames=total_frames,
                current_step=completed_steps,
                total_steps=total_steps,
                progress=1.0,
            )
            self._set_status(completed)
            self._logger.info("Completed motion sequence %r (%d frames)", sequence.name, total_frames)
            return completed

        except MotionCancelledError as exc:
            cancelled_status = MotionStatus(
                state="cancelled",
                sequence_name=sequence.name,
                current_frame_index=self.status.current_frame_index,
                total_frames=total_frames,
                current_step=self.status.current_step,
                total_steps=total_steps,
                progress=self.status.progress,
                error=str(exc),
                cancelled=True,
            )
            self._set_status(cancelled_status)
            self._logger.warning("Motion sequence %r cancelled", sequence.name)
            raise
        except Exception as exc:
            failed_status = MotionStatus(
                state="failed",
                sequence_name=sequence.name,
                current_frame_index=self.status.current_frame_index,
                total_frames=total_frames,
                current_step=self.status.current_step,
                total_steps=total_steps,
                progress=self.status.progress,
                error=str(exc),
                cancelled=False,
            )
            self._set_status(failed_status)
            self._logger.error("Motion sequence %r failed: %s", sequence.name, exc)
            raise

    def _execute_frame_targets(
        self,
        *,
        sequence_name: str,
        frame: MotionFrame,
        frame_idx: int,
        total_frames: int,
        num_steps: int,
        completed_steps: int,
        total_steps: int,
        mode: InterpolationMode,
        current_logical: dict[str, float],
    ) -> int:
        if frame.duration_s == 0.0:
            self._check_cancelled(sequence_name)
            validated = self._safety.validate_targets(
                frame.targets,
                current_angles=current_logical,
                enforce_step_limit=True,
            )
            hw_targets = self._to_hardware_targets(validated)
            self._controller.set_angles(hw_targets, duration_s=0.0)
            current_logical.update(validated)
            completed_steps += 1
            self._update_progress(
                sequence_name, frame_idx, total_frames, completed_steps, total_steps
            )
            return completed_steps

        step_duration = frame.duration_s / num_steps
        start_angles = {name: current_logical[name] for name in frame.targets}
        frame_start = self._clock()

        for step_idx in range(1, num_steps + 1):
            self._check_cancelled(sequence_name)
            t = step_idx / num_steps
            interpolated = {
                name: interpolate_value(start_angles[name], target, t, mode)
                for name, target in frame.targets.items()
            }
            validated = self._safety.validate_targets(interpolated)
            hw_targets = self._to_hardware_targets(validated)
            self._controller.set_angles(hw_targets, duration_s=step_duration)
            current_logical.update(validated)

            completed_steps += 1
            self._update_progress(
                sequence_name, frame_idx, total_frames, completed_steps, total_steps
            )

            remaining = (frame_start + step_idx * step_duration) - self._clock()
            if remaining > 0.0:
                self._wait_or_cancel(remaining, sequence_name)

        return completed_steps

    def _steps_for_frame(self, frame: MotionFrame) -> int:
        if not frame.targets:
            return 0
        if frame.duration_s == 0.0:
            return 1
        return max(1, math.floor(frame.duration_s / self._step_interval_s + 1e-9))

    def _read_logical_angles(self, joint_names: list[str]) -> dict[str, float]:
        if not joint_names:
            return {}
        slots = [self._servos[name].ics_slot for name in joint_names]
        hw_angles = self._controller.get_angles(slots)
        result: dict[str, float] = {}
        for name in joint_names:
            servo = self._servos[name]
            if servo.ics_slot not in hw_angles:
                raise ControllerConnectionError(
                    f"Servo {name!r} (slot {servo.ics_slot}) did not return an angle."
                )
            result[name] = servo.hardware_to_logical(hw_angles[servo.ics_slot])
        return result

    def _to_hardware_targets(self, logical_targets: Mapping[str, float]) -> dict[int, float]:
        return {
            self._servos[name].ics_slot: self._servos[name].logical_to_hardware(angle)
            for name, angle in logical_targets.items()
        }

    def _check_cancelled(self, sequence_name: str) -> None:
        if self._cancel_event.is_set():
            raise MotionCancelledError(f"Motion sequence {sequence_name!r} was cancelled.")

    def _wait_or_cancel(self, delay_s: float, sequence_name: str) -> None:
        self._check_cancelled(sequence_name)
        if delay_s <= 0.0:
            return
        if self._custom_sleep is not None:
            self._custom_sleep(delay_s)
            self._check_cancelled(sequence_name)
            return
        if self._cancel_event.wait(timeout=delay_s):
            raise MotionCancelledError(f"Motion sequence {sequence_name!r} was cancelled.")

    def _set_status(self, status: MotionStatus) -> None:
        with self._state_lock:
            self._status = status

    def _update_progress(
        self,
        sequence_name: str,
        frame_idx: int,
        total_frames: int,
        completed_steps: int,
        total_steps: int,
    ) -> None:
        progress = (
            min(1.0, completed_steps / total_steps)
            if total_steps > 0
            else (frame_idx + 1) / max(1, total_frames)
        )
        self._set_status(
            MotionStatus(
                state="running",
                sequence_name=sequence_name,
                current_frame_index=frame_idx,
                total_frames=total_frames,
                current_step=completed_steps,
                total_steps=total_steps,
                progress=progress,
            )
        )
