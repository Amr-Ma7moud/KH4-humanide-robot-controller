"""Tests for starter humanoid motions and offline simulation examples."""

from __future__ import annotations

import importlib.util
import subprocess
import sys
from pathlib import Path
from types import ModuleType

import pytest

from khr4 import LimitExceededError, Robot, RobotConfig
from khr4.motions import (
    DEFAULT_STAND_POSE,
    bow,
    build_bow_sequence,
    build_stand_sequence,
    build_wave_sequence,
    stand,
    wave,
)
from khr4.simulation import MockController

REPO_ROOT = Path(__file__).resolve().parent.parent
CONFIG_PATH = REPO_ROOT / "config" / "robot.yaml"


class _VirtualClock:
    def __init__(self) -> None:
        self.now = 0.0

    def time(self) -> float:
        return self.now

    def sleep(self, dt: float) -> None:
        self.now += dt


def _load_example_module(filename: str) -> ModuleType:
    path = REPO_ROOT / "examples" / filename
    spec = importlib.util.spec_from_file_location(f"example_{path.stem}", path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_starter_motions_validate_and_execute_against_robot_yaml() -> None:
    cfg = RobotConfig.from_yaml(CONFIG_PATH)
    vclock = _VirtualClock()
    ctrl = MockController.from_config(cfg, clock=vclock.time)
    robot = Robot.from_config(cfg, controller=ctrl, clock=vclock.time, sleep_fn=vclock.sleep)

    with robot:
        robot.hold()

        for seq in (stand, wave, bow):
            status = seq.execute(robot)
            assert status.state == "completed"
            assert status.progress == pytest.approx(1.0)
            # Every starter motion leaves all configured joints safely at neutral (0.0)
            for joint_name, angle in robot.get_angles().items():
                assert angle == pytest.approx(cfg.servos[joint_name].neutral_deg, abs=1e-6)

        # Composed sequence runs end-to-end cleanly
        routine = stand + wave + bow + stand
        routine_status = routine.execute(robot)
        assert routine_status.state == "completed"
        assert routine_status.total_frames == len(stand) + len(wave) + len(bow) + len(stand)


def test_motion_builders_and_validation() -> None:
    custom_cfg = RobotConfig.from_dict(
        {
            "servos": {
                "head_pan": {"ics_id": 0, "sio": 1, "neutral_deg": 5.0},
                "right_elbow": {"ics_id": 3, "sio": 1, "neutral_deg": -10.0},
            }
        }
    )
    custom_stand = build_stand_sequence(custom_cfg)
    assert custom_stand[0].targets == {"head_pan": 5.0, "right_elbow": -10.0}

    explicit_stand = build_stand_sequence({"head_pan": 2.0})
    assert explicit_stand[0].targets == {"head_pan": 2.0}
    assert set(DEFAULT_STAND_POSE) == set(RobotConfig.from_yaml(CONFIG_PATH).servos)

    wave_3 = build_wave_sequence(cycles=3)
    assert len(wave_3) == 1 + 3 * 2 + 1
    with pytest.raises(ValueError, match="cycles"):
        build_wave_sequence(cycles=0)
    with pytest.raises(ValueError, match="cycles"):
        build_wave_sequence(cycles=True)  # type: ignore[arg-type]

    gentle_bow = build_bow_sequence(bow_angle_deg=15.0, hold_s=0.2)
    assert gentle_bow[0].targets["right_hip_pitch"] == pytest.approx(15.0)
    assert gentle_bow[0].pause_s == pytest.approx(0.2)
    with pytest.raises(ValueError, match="bow_angle_deg"):
        build_bow_sequence(bow_angle_deg=0.0)
    with pytest.raises(ValueError, match="bow_angle_deg"):
        build_bow_sequence(bow_angle_deg=60.0)
    with pytest.raises(ValueError, match="bow_angle_deg"):
        build_bow_sequence(bow_angle_deg=True)  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="hold_s"):
        build_bow_sequence(hold_s=-0.1)
    with pytest.raises(ValueError, match="hold_s"):
        build_bow_sequence(hold_s=False)  # type: ignore[arg-type]


def test_examples_run_cleanly_in_simulation() -> None:
    conn_mod = _load_example_module("connection_test.py")
    conn_result = conn_mod.run_connection_test(CONFIG_PATH)
    assert conn_result["mode"] == "simulation"
    assert conn_result["backend"] == "simulation"
    assert len(conn_result["discovered_slots"]) == 9
    assert conn_mod.main(["--config", str(CONFIG_PATH), "--log-level", "WARNING"]) == 0

    servo_mod = _load_example_module("servo_test.py")
    servo_result = servo_mod.run_servo_test(
        CONFIG_PATH,
        joint="head_pan",
        angle_deg=10.0,
        duration_s=0.04,
    )
    assert servo_result["initial_deg"] == pytest.approx(0.0)
    assert servo_result["reached_deg"] == pytest.approx(10.0)
    assert servo_result["final_deg"] == pytest.approx(0.0)
    assert (
        servo_mod.main(
            [
                "--config",
                str(CONFIG_PATH),
                "--joint",
                "head_pan",
                "--angle",
                "10.0",
                "--duration",
                "0.04",
                "--log-level",
                "WARNING",
            ]
        )
        == 0
    )

    with pytest.raises(LimitExceededError):
        servo_mod.run_servo_test(CONFIG_PATH, joint="head_pan", angle_deg=120.0, duration_s=0.04)

    wave_mod = _load_example_module("wave_motion.py")
    wave_status = wave_mod.run_wave_motion(CONFIG_PATH, motion_name="wave", time_scale=0.08)
    assert wave_status.state == "completed"
    assert (
        wave_mod.main(
            [
                "--config",
                str(CONFIG_PATH),
                "--motion",
                "bow",
                "--time-scale",
                "0.08",
                "--log-level",
                "WARNING",
            ]
        )
        == 0
    )
    with pytest.raises(ValueError, match="Unknown motion"):
        wave_mod.run_wave_motion(CONFIG_PATH, motion_name="backflip")


def test_examples_run_as_cli_scripts() -> None:
    for script, extra_args in (
        ("connection_test.py", []),
        ("servo_test.py", ["--duration", "0.04"]),
        ("wave_motion.py", ["--time-scale", "0.08"]),
    ):
        proc = subprocess.run(
            [sys.executable, str(REPO_ROOT / "examples" / script), *extra_args],
            capture_output=True,
            text=True,
            check=False,
        )
        assert proc.returncode == 0, f"{script} failed: {proc.stderr}"
