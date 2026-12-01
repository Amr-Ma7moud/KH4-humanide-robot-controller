"""High-level Robot facade coordinating controller, servos, safety, sensors, and motion."""

from __future__ import annotations

from collections.abc import Callable, Mapping, Sequence
from pathlib import Path
from types import MappingProxyType
from typing import Self

from khr4.config import RobotConfig
from khr4.control.motion_engine import (
    DEFAULT_STEP_INTERVAL_S,
    MotionEngine,
    MotionStatus,
)
from khr4.control.motion_sequence import (
    InterpolationMode,
    MotionFrame,
    MotionSequence,
)
from khr4.exceptions import ControllerConnectionError, ControllerError, SafetyError
from khr4.hardware.controller_interface import ControllerInterface, ServoState
from khr4.hardware.rcb4_controller import RCB4Controller
from khr4.hardware.servo import Servo
from khr4.safety.safety_manager import EmergencyStopMode, SafetyManager
from khr4.sensors.accelerometer import AccelerometerReading, AccelerometerSensor
from khr4.sensors.analog import (
    AnalogChannelReading,
    AnalogInput,
    BatteryMonitor,
    BatteryReading,
    CalibratedAnalogSensor,
)
from khr4.sensors.gyro import GyroReading, GyroSensor
from khr4.simulation.mock_controller import MockController
from khr4.utils.logging import get_logger


def _build_controller_from_config(config: RobotConfig) -> ControllerInterface:
    if config.mode == "simulation":
        return MockController.from_config(config)
    return RCB4Controller.from_config(config)


class Robot:
    """High-level facade for controlling a KHR-3HV / KHR-4HV humanoid robot."""

    def __init__(
        self,
        config: RobotConfig,
        controller: ControllerInterface | None = None,
        *,
        safety: SafetyManager | None = None,
        motion_engine: MotionEngine | None = None,
        step_interval_s: float | None = None,
        default_interpolation: InterpolationMode = "smoothstep",
        clock: Callable[[], float] | None = None,
        sleep_fn: Callable[[float], None] | None = None,
    ) -> None:
        self._config = config
        self._controller = controller or _build_controller_from_config(config)
        self._safety = safety or SafetyManager(config, self._controller)
        self._logger = get_logger("control.robot")

        self._servos: dict[str, Servo] = {
            name: Servo(servo_cfg, self._controller, safety=self._safety)
            for name, servo_cfg in config.servos.items()
        }

        effective_step_interval = (
            max(DEFAULT_STEP_INTERVAL_S, config.frame_period_ms / 1000.0)
            if step_interval_s is None
            else step_interval_s
        )
        self._motion_engine = motion_engine or MotionEngine(
            self._controller,
            self._servos,
            self._safety,
            default_interpolation=default_interpolation,
            step_interval_s=effective_step_interval,
            clock=clock,
            sleep_fn=sleep_fn,
        )

        self._battery_monitor = BatteryMonitor(
            self._controller,
            min_volts=config.safety.min_battery_volts,
        )
        self._gyros: dict[str, GyroSensor] = {}
        self._accelerometers: dict[str, AccelerometerSensor] = {}
        self._analog_sensors: dict[str, CalibratedAnalogSensor] = {}

        for sensor_name, sensor_cfg in config.sensors.items():
            if sensor_cfg.kind == "gyro":
                self._gyros[sensor_name] = GyroSensor(self._controller, sensor_cfg)
            elif sensor_cfg.kind == "accelerometer":
                self._accelerometers[sensor_name] = AccelerometerSensor(
                    self._controller, sensor_cfg
                )
            else:
                self._analog_sensors[sensor_name] = CalibratedAnalogSensor(
                    self._controller, sensor_cfg, expected_kind="analog"
                )

    @classmethod
    def from_config(
        cls,
        source: str | Path | RobotConfig,
        *,
        controller: ControllerInterface | None = None,
        step_interval_s: float | None = None,
        default_interpolation: InterpolationMode = "smoothstep",
        clock: Callable[[], float] | None = None,
        sleep_fn: Callable[[float], None] | None = None,
    ) -> Robot:
        """Instantiate a :class:`Robot` from a YAML config path or :class:`RobotConfig`."""
        config = source if isinstance(source, RobotConfig) else RobotConfig.from_yaml(source)
        return cls(
            config,
            controller=controller,
            step_interval_s=step_interval_s,
            default_interpolation=default_interpolation,
            clock=clock,
            sleep_fn=sleep_fn,
        )

    @property
    def config(self) -> RobotConfig:
        return self._config

    @property
    def controller(self) -> ControllerInterface:
        return self._controller

    @property
    def safety(self) -> SafetyManager:
        return self._safety

    @property
    def motion_engine(self) -> MotionEngine:
        return self._motion_engine

    @property
    def mode(self) -> str:
        return self._config.mode

    @property
    def is_connected(self) -> bool:
        return self._controller.is_connected

    @property
    def is_initialized(self) -> bool:
        return self._safety.is_initialized

    @property
    def motion_status(self) -> MotionStatus:
        return self._motion_engine.status

    @property
    def servos(self) -> Mapping[str, Servo]:
        return MappingProxyType(self._servos)

    @property
    def gyros(self) -> Mapping[str, GyroSensor]:
        return MappingProxyType(self._gyros)

    @property
    def accelerometers(self) -> Mapping[str, AccelerometerSensor]:
        return MappingProxyType(self._accelerometers)

    def get_servo(self, name: str) -> Servo:
        """Return the configured :class:`Servo` for ``name``."""
        if name not in self._servos:
            raise SafetyError(
                f"Unknown joint {name!r}; configured joints: {sorted(self._servos)}"
            )
        return self._servos[name]

    def connect(self, *, hold: bool = False) -> None:
        """Connect to the configured controller and mark the robot initialized."""
        self._controller.connect()
        self._safety.mark_initialized()
        self._safety.check_battery_if_available()
        if hold:
            self.hold()

    def disconnect(self, *, free_on_disconnect: bool = False) -> None:
        """Cancel any active motion, optionally free servos, and disconnect."""
        if self._motion_engine.is_running:
            self._motion_engine.cancel()
        if free_on_disconnect and self._controller.is_connected:
            try:
                self.free()
            except ControllerError as exc:
                self._logger.warning("Failed to free servos during disconnect: %s", exc)
        self._safety.mark_uninitialized()
        self._controller.disconnect()

    def __enter__(self) -> Self:
        self.connect()
        return self

    def __exit__(self, exc_type: object, exc_val: object, exc_tb: object) -> None:
        self.disconnect()

    def discover_servos(self) -> list[int]:
        """Return sorted physical ICS slot numbers discovered on the controller."""
        return self._controller.discover_servos()

    def hold(self, joint_names: Sequence[str] | None = None) -> None:
        """Enable holding torque (Servo ON) on requested or all configured joints."""
        names = self._resolve_joint_names(joint_names)
        self._safety.assert_motion_allowed(names)
        if not names:
            return
        slots = [self._servos[name].ics_slot for name in names]
        self._controller.hold(slots)
        for name in names:
            self._servos[name].sync_torque_state(True)

    def free(self, joint_names: Sequence[str] | None = None) -> None:
        """Disable holding torque (Servo FREE) on requested or all configured joints."""
        names = self._resolve_joint_names(joint_names)
        if self._motion_engine.is_running:
            self._motion_engine.cancel()
        if not names:
            return
        slots = [self._servos[name].ics_slot for name in names]
        self._controller.free(slots)
        for name in names:
            self._servos[name].sync_torque_state(False)

    def apply_servo_parameters(
        self,
        joint_names: Sequence[str] | None = None,
        *,
        speed: int | None = None,
        stretch: int | None = None,
    ) -> None:
        """Apply configured or explicit speed/stretch parameters to servos."""
        names = self._resolve_joint_names(joint_names)
        self._safety.assert_motion_allowed(names)
        for name in names:
            self._servos[name].apply_parameters(speed=speed, stretch=stretch)

    def emergency_stop(
        self,
        reason: str = "Emergency stop triggered",
        *,
        mode: EmergencyStopMode = "free",
    ) -> None:
        """Trigger latched emergency stop, cancelling motion and freeing/holding servos."""
        self._safety.emergency_stop(reason, mode=mode)
        if mode == "free":
            for servo in self._servos.values():
                servo.sync_torque_state(False)

    def reset_emergency_stop(self) -> None:
        """Clear a latched emergency stop after manual safety inspection."""
        self._safety.reset_emergency_stop()

    def move_to(
        self,
        targets: Mapping[str, float],
        duration_s: float = 0.5,
        *,
        interpolation: InterpolationMode | None = None,
    ) -> MotionStatus:
        """Move one or more logical joints to target angles (degrees)."""
        frame = MotionFrame(
            targets=targets,
            duration_s=duration_s,
            interpolation=interpolation,
        )
        sequence = MotionSequence(
            name="move_to",
            frames=(frame,),
            interpolation=interpolation or self._motion_engine.default_interpolation,
        )
        return self._motion_engine.execute(sequence, interpolation=interpolation)

    def move_to_neutral(
        self,
        duration_s: float = 0.8,
        *,
        joint_names: Sequence[str] | None = None,
        interpolation: InterpolationMode | None = None,
    ) -> MotionStatus:
        """Move selected (or all configured) joints to their ``neutral_deg`` pose."""
        names = self._resolve_joint_names(joint_names)
        targets = {name: self._servos[name].neutral_deg for name in names}
        return self.move_to(targets, duration_s=duration_s, interpolation=interpolation)

    def execute(
        self,
        sequence: MotionSequence,
        *,
        interpolation: InterpolationMode | None = None,
    ) -> MotionStatus:
        """Execute a reusable :class:`MotionSequence` through the motion engine."""
        return self._motion_engine.execute(sequence, interpolation=interpolation)

    def cancel_motion(self) -> None:
        """Cancel any currently running motion sequence."""
        self._motion_engine.cancel()

    def get_angles(self, joint_names: Sequence[str] | None = None) -> dict[str, float]:
        """Read current angles in logical degrees for requested or all configured joints."""
        names = self._resolve_joint_names(joint_names)
        if not names:
            return {}
        slots = [self._servos[name].ics_slot for name in names]
        hw_angles = self._controller.get_angles(slots)
        result: dict[str, float] = {}
        for name in names:
            servo = self._servos[name]
            if servo.ics_slot not in hw_angles:
                raise ControllerConnectionError(
                    f"Servo {name!r} (slot {servo.ics_slot}) did not return an angle."
                )
            result[name] = servo.hardware_to_logical(hw_angles[servo.ics_slot])
        return result

    def get_servo_states(
        self, joint_names: Sequence[str] | None = None
    ) -> dict[str, ServoState]:
        """Return logical :class:`ServoState` snapshots keyed by joint name."""
        names = self._resolve_joint_names(joint_names)
        if not names:
            return {}
        angles = self.get_angles(names)
        moving = self._controller.is_moving()
        states: dict[str, ServoState] = {}
        for name in names:
            servo = self._servos[name]
            current = angles[name]
            states[name] = ServoState(
                ics_slot=servo.ics_slot,
                angle_deg=current,
                target_deg=current,
                torque_enabled=servo.torque_enabled,
                moving=moving,
            )
        return states

    # -- Sensor accessors --

    def read_battery(self) -> BatteryReading:
        """Read battery voltage from AD0 and log warnings when low."""
        return self._safety.check_battery()

    def read_battery_voltage(self) -> float:
        """Return current battery voltage in volts from AD0."""
        return self.read_battery().volts

    def read_analog_raw(self, channel: int) -> int:
        """Read raw integer ADC count from channel 0..10."""
        return self._controller.read_adc_raw(channel)

    def read_analog(self, channel: int) -> AnalogChannelReading:
        """Read raw count and 0-5V input estimate from an ADC channel."""
        return AnalogInput(self._controller, channel).read()

    def read_pio(self) -> int:
        """Read the 10-bit PIO digital input bitmask."""
        return self._controller.read_pio()

    def read_gyro(self, name: str) -> GyroReading:
        """Read a configured gyroscope sensor by name."""
        if name not in self._gyros:
            raise KeyError(
                f"Unknown gyro sensor {name!r}; configured gyros: {sorted(self._gyros)}"
            )
        return self._gyros[name].read()

    def read_accelerometer(self, name: str) -> AccelerometerReading:
        """Read a configured accelerometer sensor by name."""
        if name not in self._accelerometers:
            raise KeyError(
                f"Unknown accelerometer sensor {name!r}; "
                f"configured accelerometers: {sorted(self._accelerometers)}"
            )
        return self._accelerometers[name].read()

    def read_sensor(
        self, name: str
    ) -> GyroReading | AccelerometerReading | AnalogChannelReading:
        """Read any configured external sensor by name."""
        if name in self._gyros:
            return self._gyros[name].read()
        if name in self._accelerometers:
            return self._accelerometers[name].read()
        if name in self._analog_sensors:
            sensor = self._analog_sensors[name]
            return AnalogInput(self._controller, sensor.config.channel).read()
        raise KeyError(
            f"Unknown sensor {name!r}; configured sensors: {sorted(self._config.sensors)}"
        )

    def _resolve_joint_names(self, joint_names: Sequence[str] | None) -> list[str]:
        if joint_names is None:
            return list(self._servos.keys())
        names = list(joint_names)
        unknown = [name for name in names if name not in self._servos]
        if unknown:
            raise SafetyError(
                f"Unknown joint(s) {unknown}; configured joints: {sorted(self._servos)}"
            )
        return names
