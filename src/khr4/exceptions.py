"""Domain exception hierarchy for the KHR-4HV control framework."""


class KHR4Error(Exception):
    """Base exception for all KHR-4HV framework errors."""


class ConfigError(KHR4Error):
    """Raised when configuration loading or validation fails."""


class ControllerError(KHR4Error):
    """Base exception for controller communication and command failures."""


class ControllerConnectionError(ControllerError):
    """Raised when opening, maintaining, or using a controller connection fails."""


class CommunicationTimeoutError(ControllerError):
    """Raised when a controller response or interpolation wait times out."""


class SafetyError(KHR4Error):
    """Base exception for safety rule violations."""


class CalibrationError(SafetyError):
    """Raised when physical hardware operation is attempted without calibration."""


class LimitExceededError(SafetyError):
    """Raised when a servo command exceeds configured angle or speed limits."""


class MotionCancelledError(KHR4Error):
    """Raised when a running motion sequence is cancelled."""
