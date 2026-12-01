"""Tests for MotionFrame, MotionSequence, MotionEngine, and Robot facade."""

from __future__ import annotations

import threading
import time
from pathlib import Path

import pytest

from khr4 import (
    CalibrationError,
    CommunicationTimeoutError,
    ControllerConnectionError,
    ControllerError,
    LimitExceededError,
    MotionCancelledError,
    MotionEngine,
    MotionFrame,
    MotionSequence,
    Robot,
    RobotConfig,
    SafetyError,
)
from khr4.safety import SafetyManager
from khr4.control import (
    DEFAULT_STEP_INTERVAL_S,
    MIN_STEP_INTERVAL_S,
    cubic_hermite,
    interpolate_value,
    interpolation_factor,
)
from khr4.hardware import RCB4Controller, Servo
from khr4.simulation import MockController


class _VirtualClock:
    def __init__(self) -> None:
        self.now = 0.0
        self.sleeps: list[float] = []

    def time(self) -> float:
        return self.now

    def sleep(self, dt: float) -> None:
        self.sleeps.append(dt)
        self.now += dt


def _make_robot_config(
    *,
    mode: str = "simulation",
    calibrated: bool = False,
    joint_calibrated: bool = False,
    max_step_deg: float = 30.0,
) -> RobotConfig:
    return RobotConfig.from_dict(
        {
            "name": "test_khr4",
            "mode": mode,
            "calibrated": calibrated,
            "frame_period_ms": 15,
            "safety": {
                "require_calibration_for_hardware": True,
                "default_speed": 40,
                "max_speed": 80,
                "max_step_deg": max_step_deg,
                "min_battery_volts": 9.0,
            },
            "servos": {
                "head_pan": {
                    "ics_id": 0,
                    "sio": 1,
                    "min_angle_deg": -60.0,
                    "max_angle_deg": 60.0,
                    "neutral_deg": 0.0,
                    "speed": 40,
                    "stretch": 60,
                    "calibrated": joint_calibrated,
                },
                "right_shoulder": {
                    "ics_id": 1,
                    "sio": 1,
                    "min_angle_deg": -90.0,
                    "max_angle_deg": 90.0,
                    "neutral_deg": 10.0,
                    "trim_deg": 2.0,
                    "reversed": True,
                    "speed": 45,
                    "stretch": 65,
                    "calibrated": joint_calibrated,
                },
                "left_shoulder": {
                    "ics_id": 1,
                    "sio": 2,
                    "min_angle_deg": -90.0,
                    "max_angle_deg": 90.0,
                    "neutral_deg": -10.0,
                    "speed": 45,
                    "stretch": 65,
                    "calibrated": joint_calibrated,
                },
            },
            "sensors": {
                "gyro_pitch": {
                    "channel": 1,
                    "kind": "gyro",
                    "axis": "pitch",
                    "zero_offset_raw": 512.0,
                    "scale": 0.5,
                    "unit": "deg/s",
                    "calibrated": True,
                },
                "accel_x": {
                    "channel": 2,
                    "kind": "accelerometer",
                    "axis": "x",
                    "zero_offset_raw": 500.0,
                    "scale": 0.01,
                    "unit": "g",
                    "calibrated": True,
                },
                "aux_analog": {
                    "channel": 3,
                    "kind": "analog",
                },
            },
        }
    )


def test_motion_frame_and_sequence_validation_and_immutability() -> None:
    frame = MotionFrame(targets={"head_pan": 20}, duration_s=0.4, pause_s=0.1, label="look")
    assert frame.targets == {"head_pan": 20.0}
    assert frame.total_time_s == pytest.approx(0.5)
    with pytest.raises(TypeError):
        frame.targets["head_pan"] = 99.0  # type: ignore[index]

    with pytest.raises(ValueError, match="mapping"):
        MotionFrame(targets=["head_pan"], duration_s=0.2)  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="Joint name"):
        MotionFrame(targets={"": 10.0}, duration_s=0.2)
    with pytest.raises(ValueError, match="numeric"):
        MotionFrame(targets={"head_pan": True}, duration_s=0.2)  # type: ignore[dict-item]
    with pytest.raises(ValueError, match="finite"):
        MotionFrame(targets={"head_pan": float("nan")}, duration_s=0.2)
    with pytest.raises(ValueError, match="duration_s"):
        MotionFrame(targets={"head_pan": 0.0}, duration_s=-0.1)
    with pytest.raises(ValueError, match="pause_s"):
        MotionFrame(targets={"head_pan": 0.0}, duration_s=0.2, pause_s=True)  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="Unsupported interpolation"):
        MotionFrame(targets={"head_pan": 0.0}, duration_s=0.2, interpolation="spline")  # type: ignore[arg-type]

    with pytest.raises(ValueError, match="name"):
        MotionSequence(name="  ", frames=[frame])
    with pytest.raises(ValueError, match="MotionFrame"):
        MotionSequence(name="bad", frames=["not_a_frame"])  # type: ignore[list-item]
    with pytest.raises(ValueError, match="Unsupported interpolation"):
        MotionSequence(name="bad_mode", frames=[frame], interpolation="quintic")  # type: ignore[arg-type]


def test_motion_sequence_composition_and_helpers() -> None:
    f1 = MotionFrame({"head_pan": 15.0}, duration_s=0.2, pause_s=0.05)
    f2 = MotionFrame({"right_shoulder": 30.0}, duration_s=0.3)
    seq_a = MotionSequence(name="a", frames=[f1], interpolation="linear")
    seq_b = MotionSequence(name="b", frames=[f2], interpolation="cubic")

    combined = seq_a + seq_b + MotionFrame({"head_pan": 0.0}, duration_s=0.2)
    assert len(combined) == 3
    assert combined.total_duration_s == pytest.approx(0.75)
    assert combined.joint_names == frozenset({"head_pan", "right_shoulder"})
    assert list(combined)[0] == f1
    assert combined[1] == f2
    assert combined[0:2] == (f1, f2)

    repeated = seq_a.repeat(3)
    assert len(repeated) == 3
    assert repeated.total_duration_s == pytest.approx(0.75)
    assert seq_a.repeat(0).frames == ()

    rev = combined.reversed()
    assert rev[0].targets == {"head_pan": 0.0}
    assert rev[-1] == f1

    slow = seq_a.scaled(2.0)
    assert slow.total_duration_s == pytest.approx(0.5)
    assert slow[0].duration_s == pytest.approx(0.4)
    assert slow[0].pause_s == pytest.approx(0.1)

    with pytest.raises(TypeError):
        seq_a.then("invalid")  # type: ignore[arg-type]
    with pytest.raises(TypeError):
        _ = seq_a + 123  # type: ignore[operator]
    with pytest.raises(ValueError, match="non-negative integer"):
        seq_a.repeat(-1)
    with pytest.raises(ValueError, match="Time scale"):
        seq_a.scaled(0.0)
    with pytest.raises(ValueError, match="Time scale"):
        seq_a.scaled(False)  # type: ignore[arg-type]


def test_interpolation_math_and_boundary_velocities() -> None:
    for mode in ("linear", "smoothstep", "cubic"):
        assert interpolation_factor(-0.5, mode) == pytest.approx(0.0)
        assert interpolation_factor(0.0, mode) == pytest.approx(0.0)
        assert interpolation_factor(0.5, mode) == pytest.approx(0.5)
        assert interpolation_factor(1.0, mode) == pytest.approx(1.0)
        assert interpolation_factor(1.5, mode) == pytest.approx(1.0)

    # Linear midpoint & quarter
    assert interpolate_value(10.0, 50.0, 0.25, "linear") == pytest.approx(20.0)

    # Smoothstep and cubic have zero slope at boundaries (t=0 and t=1)
    eps = 1e-5
    for mode in ("smoothstep", "cubic"):
        slope_start = (interpolation_factor(eps, mode) - 0.0) / eps
        slope_end = (1.0 - interpolation_factor(1.0 - eps, mode)) / eps
        assert slope_start == pytest.approx(0.0, abs=1e-4)
        assert slope_end == pytest.approx(0.0, abs=1e-4)
        # S-curve lags linear at t=0.25 and leads at t=0.75
        assert interpolation_factor(0.25, mode) < 0.25
        assert interpolation_factor(0.75, mode) > 0.75

    # Explicit cubic Hermite with non-zero velocity
    assert cubic_hermite(0.0, 10.0, 0.0, start_velocity=5.0, end_velocity=5.0) == pytest.approx(0.0)
    assert cubic_hermite(0.0, 10.0, 1.0, start_velocity=5.0, end_velocity=5.0) == pytest.approx(10.0)

    with pytest.raises(ValueError, match="Unsupported interpolation"):
        interpolation_factor(0.5, "invalid")  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="numeric"):
        interpolation_factor(True, "linear")  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="finite"):
        interpolation_factor(float("inf"), "linear")


def test_motion_engine_interpolation_and_board_cycle_timing() -> None:
    cfg = _make_robot_config()
    vclock = _VirtualClock()
    ctrl = MockController.from_config(cfg, clock=vclock.time)
    robot = Robot(
        cfg,
        controller=ctrl,
        step_interval_s=0.020,
        clock=vclock.time,
        sleep_fn=vclock.sleep,
    )

    with robot:
        robot.hold()
        seq = MotionSequence(
            name="multi_joint_test",
            interpolation="smoothstep",
            frames=[
                MotionFrame(
                    targets={"head_pan": 40.0, "right_shoulder": 50.0},
                    duration_s=0.10,
                    pause_s=0.04,
                ),
                MotionFrame(
                    targets={"head_pan": 0.0},
                    duration_s=0.05,  # 2 steps of 0.025 s (>= 20 ms)
                    interpolation="linear",
                ),
            ],
        )
        status = robot.execute(seq)

        assert status.state == "completed"
        assert status.progress == pytest.approx(1.0)
        assert status.total_frames == 2
        assert status.total_steps == 7  # 5 steps + 2 steps
        assert status.current_step == 7
        assert vclock.now == pytest.approx(0.19)

        angles = robot.get_angles(["head_pan", "right_shoulder"])
        assert angles["head_pan"] == pytest.approx(0.0)
        assert angles["right_shoulder"] == pytest.approx(50.0)

        # Verify every set_angles command respected >= 15-20 ms step interval
        set_cmds = [c for c in ctrl.command_history if c["action"] == "set_angles"]
        assert len(set_cmds) == 7
        assert all(cmd["duration_s"] >= MIN_STEP_INTERVAL_S for cmd in set_cmds)
        assert set_cmds[0]["duration_s"] == pytest.approx(0.02)
        assert set_cmds[-1]["duration_s"] == pytest.approx(0.025)

        # Verify smoothstep curve on head_pan (slot 0) in first frame (5 steps: t=0.2..1.0)
        first_frame_head = [cmd["targets"][0] for cmd in set_cmds[:5]]
        expected = [interpolate_value(0.0, 40.0, k / 5.0, "smoothstep") for k in range(1, 6)]
        assert first_frame_head == pytest.approx(expected)

        # Verify reversed + trim_deg conversion on right_shoulder (slot 2):
        # logical 50 deg + trim 2 deg -> -52 deg hardware angle
        assert set_cmds[4]["targets"][2] == pytest.approx(-52.0)


def test_motion_engine_empty_and_instant_frames_and_step_limit() -> None:
    cfg = _make_robot_config(max_step_deg=25.0)
    vclock = _VirtualClock()
    robot = Robot(
        cfg,
        controller=MockController.from_config(cfg, clock=vclock.time),
        clock=vclock.time,
        sleep_fn=vclock.sleep,
    )

    with robot:
        robot.hold()
        # Empty sequence succeeds immediately
        empty = MotionSequence(name="empty", frames=[])
        assert robot.execute(empty).state == "completed"

        # Pure pause frame with duration_s=0.0 and pause_s > 0
        pause_seq = MotionSequence(
            name="pause_only",
            frames=[
                MotionFrame(targets={}, duration_s=0.05, pause_s=0.05),
                MotionFrame(targets={}, duration_s=0.0, pause_s=0.02),
            ],
        )
        assert robot.execute(pause_seq).state == "completed"
        assert vclock.now == pytest.approx(0.12)

        # Safe un-interpolated step within max_step_deg (20 <= 25)
        status = robot.move_to({"head_pan": 20.0}, duration_s=0.0)
        assert status.state == "completed"
        assert robot.get_angles(["head_pan"])["head_pan"] == pytest.approx(20.0)

        # Un-interpolated jump exceeding max_step_deg (20 -> -20 = 40 > 25) is blocked
        with pytest.raises(LimitExceededError, match="step delta"):
            robot.move_to({"head_pan": -20.0}, duration_s=0.0)
        assert robot.motion_status.state == "failed"


def test_motion_engine_preflight_validation_prevents_partial_motion() -> None:
    cfg = _make_robot_config()
    vclock = _VirtualClock()
    robot = Robot(
        cfg,
        controller=MockController.from_config(cfg, clock=vclock.time),
        clock=vclock.time,
        sleep_fn=vclock.sleep,
    )

    with robot:
        robot.hold()
        bad_seq = MotionSequence(
            name="invalid_second_frame",
            frames=[
                MotionFrame({"head_pan": 30.0}, duration_s=0.10),
                MotionFrame({"head_pan": 120.0}, duration_s=0.10),  # exceeds [-60, 60]
            ],
        )
        with pytest.raises(LimitExceededError, match="outside configured limits"):
            robot.execute(bad_seq)
        # First frame never moved because pre-flight validation caught frame 2
        assert robot.get_angles(["head_pan"])["head_pan"] == pytest.approx(0.0)
        assert robot.motion_status.state == "failed"


def test_motion_engine_thread_safe_cancellation_and_estop() -> None:
    cfg = _make_robot_config()
    robot = Robot(cfg, step_interval_s=0.020)

    with robot:
        robot.hold()
        long_seq = MotionSequence(
            name="long_wave",
            frames=[
                MotionFrame({"head_pan": 45.0}, duration_s=0.60, pause_s=0.40),
            ],
        )

        errors: list[BaseException] = []
        started = threading.Event()

        def _runner() -> None:
            started.set()
            try:
                robot.execute(long_seq)
            except BaseException as exc:  # noqa: BLE001
                errors.append(exc)

        thread = threading.Thread(target=_runner)
        thread.start()
        started.wait(timeout=1.0)
        # Wait briefly so engine enters running state
        deadline = time.monotonic() + 1.0
        while not robot.motion_engine.is_running and time.monotonic() < deadline:
            time.sleep(0.005)
        assert robot.motion_engine.is_running is True

        robot.cancel_motion()
        thread.join(timeout=1.0)
        assert not thread.is_alive()
        assert len(errors) == 1
        assert isinstance(errors[0], MotionCancelledError)
        assert robot.motion_status.state == "cancelled"
        assert robot.motion_status.cancelled is True

        # E-stop also cancels running motion and frees servos
        errors.clear()
        started.clear()
        thread2 = threading.Thread(target=_runner)
        thread2.start()
        started.wait(timeout=1.0)
        deadline = time.monotonic() + 1.0
        while not robot.motion_engine.is_running and time.monotonic() < deadline:
            time.sleep(0.005)

        robot.emergency_stop("hardware collision risk")
        thread2.join(timeout=1.0)
        assert not thread2.is_alive()
        assert isinstance(errors[0], MotionCancelledError)
        assert robot.safety.is_estop_active is True
        assert robot.get_servo("head_pan").torque_enabled is False

        with pytest.raises(SafetyError, match="emergency stop is active"):
            robot.move_to({"head_pan": 10.0}, duration_s=0.1)

        robot.reset_emergency_stop()
        robot.hold()
        assert robot.move_to({"head_pan": 0.0}, duration_s=0.04).state == "completed"


def test_motion_engine_rejects_concurrent_execute_and_sleep_cancel() -> None:
    cfg = _make_robot_config()
    vclock = _VirtualClock()
    ctrl = MockController.from_config(cfg, clock=vclock.time)
    safety = SafetyManager(cfg, ctrl)
    servos = {name: Servo(scfg, ctrl, safety=safety) for name, scfg in cfg.servos.items()}

    engine: MotionEngine

    def _cancelling_sleep(dt: float) -> None:
        vclock.sleep(dt)
        engine.cancel()

    engine = MotionEngine(
        ctrl,
        servos,
        safety,
        step_interval_s=0.02,
        clock=vclock.time,
        sleep_fn=_cancelling_sleep,
    )

    with ctrl:
        safety.mark_initialized()
        ctrl.hold([servos["head_pan"].ics_slot])
        seq = MotionSequence("cancel_during_sleep", [MotionFrame({"head_pan": 20.0}, duration_s=0.10)])
        with pytest.raises(MotionCancelledError):
            engine.execute(seq)
        assert engine.status.state == "cancelled"

    # Concurrent execute rejection
    entered_sleep = threading.Event()
    release_sleep = threading.Event()

    def _blocking_sleep(dt: float) -> None:
        entered_sleep.set()
        release_sleep.wait(timeout=2.0)

    blocking_engine = MotionEngine(ctrl, servos, safety, sleep_fn=_blocking_sleep)
    with ctrl:
        safety.mark_initialized()
        ctrl.hold([servos["head_pan"].ics_slot])
        seq = MotionSequence("slow", [MotionFrame({"head_pan": 10.0}, duration_s=0.04)])
        t = threading.Thread(target=blocking_engine.execute, args=(seq,))
        t.start()
        assert entered_sleep.wait(timeout=1.0)
        with pytest.raises(SafetyError, match="already running"):
            blocking_engine.execute(seq)
        release_sleep.set()
        t.join(timeout=1.0)

    # When clock already overran step target before sleep, no sleep occurs
    step_calls = 0

    def _overrun_clock() -> float:
        nonlocal step_calls
        step_calls += 1
        return float(step_calls) * 10.0

    overrun_sleeps: list[float] = []
    overrun_ctrl = MockController.from_config(cfg, instant_move=True)
    overrun_safety = SafetyManager(cfg, overrun_ctrl)
    overrun_servos = {
        name: Servo(scfg, overrun_ctrl, safety=overrun_safety)
        for name, scfg in cfg.servos.items()
    }
    overrun_engine = MotionEngine(
        overrun_ctrl,
        overrun_servos,
        overrun_safety,
        clock=_overrun_clock,
        sleep_fn=overrun_sleeps.append,
    )
    with overrun_ctrl:
        overrun_safety.mark_initialized()
        overrun_ctrl.hold([overrun_servos["head_pan"].ics_slot])
        overrun_engine.execute(
            MotionSequence("overrun", [MotionFrame({"head_pan": 10.0}, duration_s=0.04)])
        )
        overrun_engine._wait_or_cancel(0.0, "overrun")
    assert overrun_sleeps == []


def test_motion_engine_constructor_and_runtime_error_propagation() -> None:
    cfg = _make_robot_config()
    ctrl = MockController.from_config(cfg, instant_move=True)
    safety = SafetyManager(cfg, ctrl)
    servos = {name: Servo(scfg, ctrl, safety=safety) for name, scfg in cfg.servos.items()}

    with pytest.raises(ValueError, match="Unsupported default_interpolation"):
        MotionEngine(ctrl, servos, safety, default_interpolation="bad")  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="step_interval_s"):
        MotionEngine(ctrl, servos, safety, step_interval_s=0.005)
    with pytest.raises(ValueError, match="step_interval_s"):
        MotionEngine(ctrl, servos, safety, step_interval_s=True)  # type: ignore[arg-type]

    engine = MotionEngine(ctrl, servos, safety)
    seq = MotionSequence("move", [MotionFrame({"head_pan": 10.0}, duration_s=0.04)])
    with pytest.raises(ValueError, match="Unsupported interpolation"):
        engine.execute(seq, interpolation="bad")  # type: ignore[arg-type]

    # Torque OFF raises ControllerError and sets failed status
    with ctrl:
        safety.mark_initialized()
        with pytest.raises(ControllerError, match="torque is OFF"):
            engine.execute(seq)
        assert engine.status.state == "failed"

        # Timeout raises CommunicationTimeoutError
        ctrl.hold([servos["head_pan"].ics_slot])
        ctrl.inject_timeout()
        with pytest.raises(CommunicationTimeoutError):
            engine.execute(seq)
        assert engine.status.state == "failed"

    # Missing slot angle from controller raises ControllerConnectionError
    class _EmptyAnglesController(MockController):
        def get_angles(self, servo_slots=None):  # type: ignore[override]
            return {}

    empty_ctrl = _EmptyAnglesController.from_config(cfg, instant_move=True)
    empty_safety = SafetyManager(cfg, empty_ctrl)
    empty_servos = {
        name: Servo(scfg, empty_ctrl, safety=empty_safety) for name, scfg in cfg.servos.items()
    }
    empty_engine = MotionEngine(empty_ctrl, empty_servos, empty_safety)
    with empty_ctrl:
        empty_safety.mark_initialized()
        with pytest.raises(ControllerConnectionError, match="did not return an angle"):
            empty_engine.execute(seq)


def test_robot_facade_lifecycle_sensors_and_hardware_guards() -> None:
    repo_root = Path(__file__).resolve().parent.parent
    robot_from_yaml = Robot.from_config(repo_root / "config" / "robot.yaml")
    assert robot_from_yaml.mode == "simulation"
    assert isinstance(robot_from_yaml.controller, MockController)
    assert robot_from_yaml.motion_engine.step_interval_s == pytest.approx(DEFAULT_STEP_INTERVAL_S)

    cfg = _make_robot_config()
    vclock = _VirtualClock()
    ctrl = MockController.from_config(cfg, battery_volts=10.4, clock=vclock.time)
    ctrl.set_adc_raw(1, 612)
    ctrl.set_adc_raw(2, 600)
    ctrl.set_adc_raw(3, 512)
    ctrl.set_pio(0b10101)

    robot = Robot.from_config(cfg, controller=ctrl, clock=vclock.time, sleep_fn=vclock.sleep)
    assert robot.config == cfg
    assert robot.is_connected is False
    assert robot.is_initialized is False
    assert set(robot.servos) == {"head_pan", "right_shoulder", "left_shoulder"}
    assert set(robot.gyros) == {"gyro_pitch"}
    assert set(robot.accelerometers) == {"accel_x"}

    robot.connect(hold=True)
    assert robot.is_connected is True
    assert robot.is_initialized is True
    assert robot.get_servo("head_pan").torque_enabled is True
    assert robot.discover_servos() == [0, 2, 3]

    robot.apply_servo_parameters(["head_pan"], speed=35, stretch=55)
    assert robot.read_battery().volts == pytest.approx(10.4, abs=0.05)
    assert robot.read_battery_voltage() == pytest.approx(10.4, abs=0.05)
    assert robot.read_analog_raw(3) == 512
    assert robot.read_analog(3).voltage == pytest.approx(2.5)
    assert robot.read_pio() == 0b10101
    assert robot.read_gyro("gyro_pitch").rate_deg_per_s == pytest.approx(50.0)
    assert robot.read_accelerometer("accel_x").acceleration == pytest.approx(1.0)
    assert robot.read_sensor("gyro_pitch").raw == 612
    assert robot.read_sensor("accel_x").raw == 600
    assert robot.read_sensor("aux_analog").raw == 512

    with pytest.raises(KeyError, match="Unknown gyro"):
        robot.read_gyro("missing")
    with pytest.raises(KeyError, match="Unknown accelerometer"):
        robot.read_accelerometer("missing")
    with pytest.raises(KeyError, match="Unknown sensor"):
        robot.read_sensor("missing")
    with pytest.raises(SafetyError, match="Unknown joint"):
        robot.get_servo("missing")
    with pytest.raises(SafetyError, match="Unknown joint"):
        robot.hold(["missing"])

    # Move via sequence.execute(robot) and move_to_neutral()
    wave_seq = MotionSequence(
        name="mini_wave",
        frames=[MotionFrame({"right_shoulder": 45.0}, duration_s=0.06)],
    )
    wave_seq.execute(robot)
    states = robot.get_servo_states(["right_shoulder"])
    assert states["right_shoulder"].angle_deg == pytest.approx(45.0)
    assert states["right_shoulder"].torque_enabled is True

    robot.move_to_neutral(duration_s=0.06)
    assert robot.get_angles(["right_shoulder"])["right_shoulder"] == pytest.approx(10.0)
    assert robot.get_angles(["left_shoulder"])["left_shoulder"] == pytest.approx(-10.0)
    assert robot.get_angles([]) == {}
    assert robot.get_servo_states([]) == {}
    robot.hold([])
    robot.free([])

    robot.emergency_stop("hold stop", mode="hold")
    assert robot.get_servo("head_pan").torque_enabled is False  # SafetyManager estop active
    robot.reset_emergency_stop()

    robot.disconnect(free_on_disconnect=True)
    assert robot.is_connected is False
    assert robot.is_initialized is False

    # free() and disconnect() cancel active motion, and disconnect tolerates free() failure
    entered = threading.Event()
    release = threading.Event()

    def _pause_sleep(dt: float) -> None:
        entered.set()
        release.wait(timeout=2.0)

    class _FreeFailingController(MockController):
        def free(self, servo_slots):  # type: ignore[override]
            raise ControllerError("free failed")

    fail_ctrl = _FreeFailingController.from_config(cfg, instant_move=True)
    fail_robot = Robot.from_config(cfg, controller=fail_ctrl, sleep_fn=_pause_sleep)
    fail_robot.connect(hold=True)
    motion_errors: list[BaseException] = []

    def _run_pause() -> None:
        try:
            fail_robot.execute(
                MotionSequence("pause", [MotionFrame({"head_pan": 10.0}, duration_s=0.04)])
            )
        except BaseException as exc:  # noqa: BLE001
            motion_errors.append(exc)

    t_free = threading.Thread(target=_run_pause)
    t_free.start()
    assert entered.wait(timeout=1.0)
    with pytest.raises(ControllerError, match="free failed"):
        fail_robot.free()
    release.set()
    t_free.join(timeout=1.0)
    assert isinstance(motion_errors[0], MotionCancelledError)

    # Disconnect while running cancels motion and logs/ignores free() error
    entered.clear()
    release.clear()
    motion_errors.clear()
    t_disc = threading.Thread(target=_run_pause)
    t_disc.start()
    assert entered.wait(timeout=1.0)
    fail_robot.disconnect(free_on_disconnect=True)
    release.set()
    t_disc.join(timeout=1.0)
    assert fail_robot.is_connected is False
    assert isinstance(motion_errors[0], MotionCancelledError)

    # Empty angles from controller raises ControllerConnectionError in get_angles
    class _NoAngleController(MockController):
        def get_angles(self, servo_slots=None):  # type: ignore[override]
            return {}

    no_angle_robot = Robot.from_config(cfg, controller=_NoAngleController.from_config(cfg))
    with no_angle_robot:
        with pytest.raises(ControllerConnectionError, match="did not return an angle"):
            no_angle_robot.get_angles(["head_pan"])

    # Uncalibrated hardware mode allows connect/discover/battery but blocks hold/motion
    hw_uncal_cfg = _make_robot_config(mode="hardware", calibrated=False, joint_calibrated=False)
    hw_default_robot = Robot.from_config(hw_uncal_cfg)
    assert isinstance(hw_default_robot.controller, RCB4Controller)

    hw_mock = MockController.from_config(hw_uncal_cfg, instant_move=True)
    hw_robot = Robot.from_config(hw_uncal_cfg, controller=hw_mock)
    with hw_robot:
        assert hw_robot.discover_servos() == [0, 2, 3]
        assert hw_robot.read_battery_voltage() > 0.0
        with pytest.raises(CalibrationError):
            hw_robot.hold()
        with pytest.raises(CalibrationError):
            hw_robot.move_to({"head_pan": 10.0}, duration_s=0.1)
