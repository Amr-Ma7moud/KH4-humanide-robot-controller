"""Typed YAML configuration loading and validation for khr4."""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Literal

import yaml

from khr4.constants import (
    MAX_ADC_CHANNEL,
    MAX_ANGLE_DEG,
    MIN_ANGLE_DEG,
    VALID_BAUDRATES,
    VALID_FRAME_PERIODS_MS,
    compute_ics_slot,
)
from khr4.exceptions import ConfigError

ControllerMode = Literal["simulation", "hardware"]
SensorKind = Literal["analog", "gyro", "accelerometer"]


@dataclass(frozen=True, slots=True)
class SerialSettings:
    """Cross-platform serial link settings."""

    port: str | None = None
    baudrate: int = 115200
    timeout_s: float = 0.2
    auto_detect: bool = True

    def __post_init__(self) -> None:
        if self.baudrate not in VALID_BAUDRATES:
            raise ConfigError(
                f"Invalid baudrate {self.baudrate}; expected one of {VALID_BAUDRATES}"
            )
        if self.timeout_s <= 0:
            raise ConfigError(f"serial.timeout_s must be positive, got {self.timeout_s}")
        if self.port is not None and not str(self.port).strip():
            raise ConfigError("serial.port cannot be an empty string; use null for auto")


@dataclass(frozen=True, slots=True)
class SafetyConfig:
    """Safety rules enforced before and during robot motion."""

    require_calibration_for_hardware: bool = True
    default_speed: int = 40
    max_speed: int = 80
    max_step_deg: float = 30.0
    min_battery_volts: float = 9.0
    warn_on_uncalibrated_sensors: bool = True

    def __post_init__(self) -> None:
        if not (1 <= self.default_speed <= 127):
            raise ConfigError(
                f"safety.default_speed must be in 1..127, got {self.default_speed}"
            )
        if not (1 <= self.max_speed <= 127):
            raise ConfigError(
                f"safety.max_speed must be in 1..127, got {self.max_speed}"
            )
        if self.default_speed > self.max_speed:
            raise ConfigError(
                f"safety.default_speed ({self.default_speed}) cannot exceed "
                f"safety.max_speed ({self.max_speed})"
            )
        if self.max_step_deg <= 0:
            raise ConfigError(
                f"safety.max_step_deg must be positive, got {self.max_step_deg}"
            )
        if self.min_battery_volts < 0:
            raise ConfigError(
                f"safety.min_battery_volts cannot be negative, got {self.min_battery_volts}"
            )


@dataclass(frozen=True, slots=True)
class ServoConfig:
    """Configuration for a single logical joint mapped to a physical ICS servo."""

    name: str
    ics_id: int
    sio: int = 1
    min_angle_deg: float = -90.0
    max_angle_deg: float = 90.0
    neutral_deg: float = 0.0
    trim_deg: float = 0.0
    reversed: bool = False
    speed: int = 40
    stretch: int = 60
    calibrated: bool = False

    def __post_init__(self) -> None:
        if not self.name.strip():
            raise ConfigError("Servo logical name must be non-empty")
        try:
            compute_ics_slot(self.ics_id, self.sio)
        except ValueError as exc:
            raise ConfigError(f"Servo {self.name!r}: {exc}") from exc

        if self.min_angle_deg < MIN_ANGLE_DEG or self.max_angle_deg > MAX_ANGLE_DEG:
            raise ConfigError(
                f"Servo {self.name!r}: limits [{self.min_angle_deg}, {self.max_angle_deg}] "
                f"must stay within hardware range [{MIN_ANGLE_DEG}, {MAX_ANGLE_DEG}]"
            )
        if self.min_angle_deg > self.max_angle_deg:
            raise ConfigError(
                f"Servo {self.name!r}: min_angle_deg ({self.min_angle_deg}) > "
                f"max_angle_deg ({self.max_angle_deg})"
            )
        if not (self.min_angle_deg <= self.neutral_deg <= self.max_angle_deg):
            raise ConfigError(
                f"Servo {self.name!r}: neutral_deg ({self.neutral_deg}) must be within "
                f"[{self.min_angle_deg}, {self.max_angle_deg}]"
            )
        if not math.isfinite(self.trim_deg):
            raise ConfigError(f"Servo {self.name!r}: trim_deg must be finite, got {self.trim_deg!r}")
        if (
            self.min_angle_deg + self.trim_deg < MIN_ANGLE_DEG
            or self.max_angle_deg + self.trim_deg > MAX_ANGLE_DEG
        ):
            raise ConfigError(
                f"Servo {self.name!r}: limits with trim_deg ({self.trim_deg}) exceed "
                f"hardware range [{MIN_ANGLE_DEG}, {MAX_ANGLE_DEG}]"
            )
        if not (1 <= self.speed <= 127):
            raise ConfigError(f"Servo {self.name!r}: speed must be 1..127, got {self.speed}")
        if not (1 <= self.stretch <= 127):
            raise ConfigError(
                f"Servo {self.name!r}: stretch must be 1..127, got {self.stretch}"
            )

    @property
    def ics_slot(self) -> int:
        """Board ICS slot index (0..34) computed from ``ics_id`` and ``sio``."""
        return compute_ics_slot(self.ics_id, self.sio)


@dataclass(frozen=True, slots=True)
class AnalogSensorConfig:
    """Configuration for an analog sensor attached to RCB-4 AD1..AD10."""

    name: str
    channel: int
    kind: SensorKind = "analog"
    axis: str | None = None
    zero_offset_raw: float = 0.0
    scale: float = 1.0
    unit: str = "raw"
    calibrated: bool = False

    def __post_init__(self) -> None:
        if not self.name.strip():
            raise ConfigError("Sensor name must be non-empty")
        if not (1 <= self.channel <= MAX_ADC_CHANNEL):
            raise ConfigError(
                f"Sensor {self.name!r}: external sensor channel must be in "
                f"1..{MAX_ADC_CHANNEL} (channel 0 is reserved for battery voltage), "
                f"got {self.channel}"
            )
        if self.kind not in ("analog", "gyro", "accelerometer"):
            raise ConfigError(f"Sensor {self.name!r}: unsupported kind {self.kind!r}")
        if self.scale == 0:
            raise ConfigError(f"Sensor {self.name!r}: scale cannot be 0")


@dataclass(frozen=True, slots=True)
class RobotConfig:
    """Top-level configuration for a KHR-3HV robot instance."""

    name: str = "khr4"
    mode: ControllerMode = "simulation"
    calibrated: bool = False
    frame_period_ms: int = 15
    serial: SerialSettings = field(default_factory=SerialSettings)
    safety: SafetyConfig = field(default_factory=SafetyConfig)
    servos: dict[str, ServoConfig] = field(default_factory=dict)
    sensors: dict[str, AnalogSensorConfig] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if self.mode not in ("simulation", "hardware"):
            raise ConfigError(
                f"mode must be 'simulation' or 'hardware', got {self.mode!r}"
            )
        if self.frame_period_ms not in VALID_FRAME_PERIODS_MS:
            raise ConfigError(
                f"frame_period_ms must be one of {VALID_FRAME_PERIODS_MS}, "
                f"got {self.frame_period_ms}"
            )
        seen_slots: dict[int, str] = {}
        for joint_name, servo in self.servos.items():
            if servo.name != joint_name:
                raise ConfigError(
                    f"Servo key {joint_name!r} does not match ServoConfig.name {servo.name!r}"
                )
            slot = servo.ics_slot
            if slot in seen_slots:
                raise ConfigError(
                    f"Duplicate ICS slot {slot} (ics_id={servo.ics_id}, sio={servo.sio}) "
                    f"for servos {seen_slots[slot]!r} and {joint_name!r}"
                )
            seen_slots[slot] = joint_name
            if servo.speed > self.safety.max_speed:
                raise ConfigError(
                    f"Servo {joint_name!r} speed ({servo.speed}) exceeds "
                    f"safety.max_speed ({self.safety.max_speed})"
                )

    @classmethod
    def from_yaml(cls, path: str | Path) -> RobotConfig:
        """Load and validate a ``RobotConfig`` from a YAML file."""
        config_path = Path(path)
        if not config_path.is_file():
            raise ConfigError(f"Configuration file not found: {config_path}")

        try:
            raw_text = config_path.read_text(encoding="utf-8")
            raw_data = yaml.safe_load(raw_text)
        except (OSError, yaml.YAMLError) as exc:
            raise ConfigError(f"Failed to parse YAML config {config_path}: {exc}") from exc

        if raw_data is None:
            raw_data = {}
        if not isinstance(raw_data, dict):
            raise ConfigError(f"Top-level YAML config must be a mapping in {config_path}")

        return cls.from_dict(raw_data)

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> RobotConfig:
        """Build and validate a ``RobotConfig`` from a plain dictionary."""
        serial_data = _require_mapping(data.get("serial", {}), "serial")
        safety_data = _require_mapping(data.get("safety", {}), "safety")
        servos_data = _require_mapping(data.get("servos", {}), "servos")
        sensors_data = _require_mapping(data.get("sensors", {}), "sensors")

        serial_cfg = _build_dataclass(SerialSettings, serial_data, "serial")
        safety_cfg = _build_dataclass(SafetyConfig, safety_data, "safety")

        servos: dict[str, ServoConfig] = {}
        for joint_name, raw_servo in servos_data.items():
            servo_map = _require_mapping(raw_servo, f"servos.{joint_name}")
            servos[str(joint_name)] = _build_dataclass(
                ServoConfig, {"name": str(joint_name), **servo_map}, f"servos.{joint_name}"
            )

        sensors: dict[str, AnalogSensorConfig] = {}
        for sensor_name, raw_sensor in sensors_data.items():
            sensor_map = _require_mapping(raw_sensor, f"sensors.{sensor_name}")
            sensors[str(sensor_name)] = _build_dataclass(
                AnalogSensorConfig,
                {"name": str(sensor_name), **sensor_map},
                f"sensors.{sensor_name}",
            )

        return cls(
            name=str(data.get("name", "khr4")),
            mode=data.get("mode", "simulation"),
            calibrated=bool(data.get("calibrated", False)),
            frame_period_ms=int(data.get("frame_period_ms", 15)),
            serial=serial_cfg,
            safety=safety_cfg,
            servos=servos,
            sensors=sensors,
        )


def _require_mapping(value: Any, section: str) -> dict[str, Any]:
    if value is None:
        return {}
    if not isinstance(value, Mapping):
        raise ConfigError(f"Config section {section!r} must be a mapping")
    return dict(value)


def _build_dataclass(cls: type[Any], values: dict[str, Any], section: str) -> Any:
    try:
        return cls(**values)
    except TypeError as exc:
        raise ConfigError(f"Invalid fields in config section {section!r}: {exc}") from exc
