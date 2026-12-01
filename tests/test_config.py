"""Tests for YAML configuration loading and validation."""

from pathlib import Path

import pytest

from khr4.config import RobotConfig, ServoConfig
from khr4.exceptions import ConfigError
from khr4.hardware import compute_ics_slot, split_ics_slot


def test_load_default_robot_yaml() -> None:
    repo_root = Path(__file__).resolve().parent.parent
    cfg = RobotConfig.from_yaml(repo_root / "config" / "robot.yaml")

    assert cfg.mode == "simulation"
    assert cfg.calibrated is False
    assert cfg.frame_period_ms == 15
    assert cfg.serial.baudrate == 115200
    assert cfg.safety.require_calibration_for_hardware is True
    assert "right_shoulder_pitch" in cfg.servos
    assert cfg.servos["right_shoulder_pitch"].ics_slot == compute_ics_slot(1, 1)
    assert cfg.servos["left_shoulder_pitch"].ics_slot == compute_ics_slot(1, 2)
    assert "gyro_pitch" in cfg.sensors


def test_ics_slot_roundtrip() -> None:
    for ics_id in range(0, 17):
        for sio in (1, 2):
            slot = compute_ics_slot(ics_id, sio)
            assert split_ics_slot(slot) == (ics_id, sio)


def test_missing_config_file_raises_config_error(tmp_path: Path) -> None:
    with pytest.raises(ConfigError, match="not found"):
        RobotConfig.from_yaml(tmp_path / "does_not_exist.yaml")


def test_invalid_yaml_raises_config_error(tmp_path: Path) -> None:
    bad_file = tmp_path / "bad.yaml"
    bad_file.write_text("servos: [unclosed", encoding="utf-8")
    with pytest.raises(ConfigError, match="Failed to parse YAML"):
        RobotConfig.from_yaml(bad_file)


def test_rejects_duplicate_ics_slots() -> None:
    with pytest.raises(ConfigError, match="Duplicate ICS slot"):
        RobotConfig.from_dict(
            {
                "servos": {
                    "joint_a": {"ics_id": 2, "sio": 1},
                    "joint_b": {"ics_id": 2, "sio": 1},
                }
            }
        )


def test_rejects_invalid_baudrate() -> None:
    with pytest.raises(ConfigError, match="Invalid baudrate"):
        RobotConfig.from_dict({"serial": {"baudrate": 9600}})


def test_rejects_invalid_frame_period() -> None:
    with pytest.raises(ConfigError, match="frame_period_ms"):
        RobotConfig.from_dict({"frame_period_ms": 12})


def test_rejects_servo_speed_above_safety_cap() -> None:
    with pytest.raises(ConfigError, match="exceeds safety.max_speed"):
        RobotConfig.from_dict(
            {
                "safety": {"max_speed": 50, "default_speed": 30},
                "servos": {"head_pan": {"ics_id": 0, "sio": 1, "speed": 60}},
            }
        )


def test_rejects_servo_angle_limits_outside_hardware_range() -> None:
    with pytest.raises(ConfigError, match="hardware range"):
        ServoConfig(name="head", ics_id=0, min_angle_deg=-150.0, max_angle_deg=90.0)


def test_rejects_neutral_outside_limits() -> None:
    with pytest.raises(ConfigError, match="neutral_deg"):
        ServoConfig(
            name="head",
            ics_id=0,
            min_angle_deg=-30.0,
            max_angle_deg=30.0,
            neutral_deg=45.0,
        )


def test_rejects_external_sensor_on_battery_channel_zero() -> None:
    with pytest.raises(ConfigError, match="channel 0 is reserved"):
        RobotConfig.from_dict({"sensors": {"bad": {"channel": 0}}})
