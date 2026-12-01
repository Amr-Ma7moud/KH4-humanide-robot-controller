"""Tests for YAML configuration loading and validation."""

from pathlib import Path

import pytest

from khr4.config import (
    AnalogSensorConfig,
    RobotConfig,
    SafetyConfig,
    SerialSettings,
    ServoConfig,
)
from khr4.constants import deg_to_ics_position, ics_position_to_deg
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


def test_rejects_trim_pushing_limits_outside_hardware_range() -> None:
    with pytest.raises(ConfigError, match="trim_deg"):
        ServoConfig(
            name="head",
            ics_id=0,
            min_angle_deg=-130.0,
            max_angle_deg=130.0,
            trim_deg=10.0,
        )


def test_rejects_external_sensor_on_battery_channel_zero() -> None:
    with pytest.raises(ConfigError, match="channel 0 is reserved"):
        RobotConfig.from_dict({"sensors": {"bad": {"channel": 0}}})


def test_config_validation_edge_cases(tmp_path: Path) -> None:
    # SerialSettings
    with pytest.raises(ConfigError, match="timeout_s"):
        SerialSettings(timeout_s=0)
    with pytest.raises(ConfigError, match="serial.port"):
        SerialSettings(port="   ")

    # SafetyConfig
    with pytest.raises(ConfigError, match="default_speed"):
        SafetyConfig(default_speed=0)
    with pytest.raises(ConfigError, match="max_speed"):
        SafetyConfig(max_speed=128)
    with pytest.raises(ConfigError, match="cannot exceed"):
        SafetyConfig(default_speed=60, max_speed=40)
    with pytest.raises(ConfigError, match="max_step_deg"):
        SafetyConfig(max_step_deg=0)
    with pytest.raises(ConfigError, match="min_battery_volts"):
        SafetyConfig(min_battery_volts=-0.5)

    # ServoConfig
    with pytest.raises(ConfigError, match="non-empty"):
        ServoConfig(name="   ", ics_id=0)
    with pytest.raises(ConfigError, match="ics_id"):
        ServoConfig(name="bad_id", ics_id=99)
    with pytest.raises(ConfigError, match="min_angle_deg"):
        ServoConfig(name="bad_bounds", ics_id=0, min_angle_deg=20.0, max_angle_deg=10.0)
    with pytest.raises(ConfigError, match="trim_deg must be finite"):
        ServoConfig(name="bad_trim", ics_id=0, trim_deg=float("nan"))
    with pytest.raises(ConfigError, match="speed must be"):
        ServoConfig(name="bad_speed", ics_id=0, speed=0)
    with pytest.raises(ConfigError, match="stretch must be"):
        ServoConfig(name="bad_stretch", ics_id=0, stretch=200)

    # AnalogSensorConfig
    with pytest.raises(ConfigError, match="non-empty"):
        AnalogSensorConfig(name=" ", channel=1)
    with pytest.raises(ConfigError, match="unsupported kind"):
        AnalogSensorConfig(name="bad", channel=1, kind="lidar")  # type: ignore[arg-type]
    with pytest.raises(ConfigError, match="scale cannot be 0"):
        AnalogSensorConfig(name="bad", channel=1, scale=0.0)

    # RobotConfig
    with pytest.raises(ConfigError, match="mode must be"):
        RobotConfig(mode="other")  # type: ignore[arg-type]
    with pytest.raises(ConfigError, match="does not match"):
        RobotConfig(servos={"joint_a": ServoConfig(name="joint_b", ics_id=0)})

    # YAML / dict edge cases
    empty_yaml = tmp_path / "empty.yaml"
    empty_yaml.write_text("", encoding="utf-8")
    cfg_empty = RobotConfig.from_yaml(empty_yaml)
    assert cfg_empty.mode == "simulation"

    list_yaml = tmp_path / "list.yaml"
    list_yaml.write_text("- item\n", encoding="utf-8")
    with pytest.raises(ConfigError, match="must be a mapping"):
        RobotConfig.from_yaml(list_yaml)

    cfg_none_section = RobotConfig.from_dict({"serial": None})
    assert cfg_none_section.serial == SerialSettings()

    with pytest.raises(ConfigError, match="must be a mapping"):
        RobotConfig.from_dict({"serial": ["bad"]})
    with pytest.raises(ConfigError, match="Invalid fields"):
        RobotConfig.from_dict({"serial": {"unknown": 1}})


def test_constants_validation_edge_cases() -> None:
    with pytest.raises(ValueError, match="sio must be"):
        compute_ics_slot(0, sio=3)
    with pytest.raises(ValueError, match="ics_id must be"):
        compute_ics_slot(32, sio=1)
    with pytest.raises(ValueError, match="exceeds board servo slot range"):
        compute_ics_slot(17, sio=2)
    with pytest.raises(ValueError, match="ics_slot must be"):
        split_ics_slot(35)
    with pytest.raises(ValueError, match="finite"):
        deg_to_ics_position(float("nan"))
    with pytest.raises(ValueError, match="outside hardware range"):
        deg_to_ics_position(140.0)
    with pytest.raises(ValueError, match="must be an int"):
        ics_position_to_deg(7500.0)  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="outside valid range"):
        ics_position_to_deg(2000)
