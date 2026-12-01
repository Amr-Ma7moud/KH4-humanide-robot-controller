"""KHR-4HV / KHR-3HV Python robotics control framework."""

import logging

from khr4.config import AnalogSensorConfig, RobotConfig, SafetyConfig, SerialSettings, ServoConfig
from khr4.control import MotionEngine, MotionFrame, MotionSequence, MotionStatus, Robot
from khr4.exceptions import (
    CalibrationError,
    CommunicationTimeoutError,
    ConfigError,
    ControllerConnectionError,
    ControllerError,
    KHR4Error,
    LimitExceededError,
    MotionCancelledError,
    SafetyError,
)
from khr4.utils.logging import configure_logging, get_logger

logging.getLogger("khr4").addHandler(logging.NullHandler())

__version__ = "0.1.0"

__all__ = [
    "AnalogSensorConfig",
    "CalibrationError",
    "CommunicationTimeoutError",
    "ConfigError",
    "ControllerConnectionError",
    "ControllerError",
    "KHR4Error",
    "LimitExceededError",
    "MotionCancelledError",
    "MotionEngine",
    "MotionFrame",
    "MotionSequence",
    "MotionStatus",
    "Robot",
    "RobotConfig",
    "SafetyConfig",
    "SafetyError",
    "SerialSettings",
    "ServoConfig",
    "__version__",
    "configure_logging",
    "get_logger",
]
