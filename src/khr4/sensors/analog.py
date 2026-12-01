"""Analog ADC channel, battery voltage, and calibration helpers for RCB-4HV."""

from __future__ import annotations

from dataclasses import dataclass

from khr4.config import AnalogSensorConfig
from khr4.hardware.controller_interface import (
    MAX_ADC_CHANNEL,
    MIN_ADC_CHANNEL,
    ControllerInterface,
)
from khr4.utils.logging import get_logger

DEFAULT_AD_VREF_VOLTS = 5.0
ADC_RESOLUTION_COUNTS = 1024.0


@dataclass(frozen=True, slots=True)
class AnalogChannelReading:
    """Raw ADC count and estimated input voltage (0-5V) for AD1..AD10."""

    channel: int
    raw: int
    voltage: float


@dataclass(frozen=True, slots=True)
class BatteryReading:
    """Battery voltage reading from internal AD0 channel."""

    volts: float
    is_low: bool


class BatteryMonitor:
    """Reads battery voltage from internal ADC channel 0 (AD0)."""

    def __init__(
        self,
        controller: ControllerInterface,
        *,
        min_volts: float = 9.0,
    ) -> None:
        if min_volts < 0:
            raise ValueError(f"min_volts cannot be negative, got {min_volts}")
        self._controller = controller
        self._min_volts = min_volts

    @property
    def min_volts(self) -> float:
        return self._min_volts

    def read(self) -> BatteryReading:
        """Read current battery voltage and compare against ``min_volts``."""
        volts = self._controller.read_battery_voltage()
        return BatteryReading(volts=volts, is_low=volts < self._min_volts)


class AnalogInput:
    """Direct reader for an RCB-4HV analog channel (AD0..AD10)."""

    def __init__(
        self,
        controller: ControllerInterface,
        channel: int,
        *,
        vref_volts: float = DEFAULT_AD_VREF_VOLTS,
    ) -> None:
        if not (MIN_ADC_CHANNEL <= channel <= MAX_ADC_CHANNEL):
            raise ValueError(
                f"ADC channel must be in {MIN_ADC_CHANNEL}..{MAX_ADC_CHANNEL}, got {channel}"
            )
        if vref_volts <= 0:
            raise ValueError(f"vref_volts must be positive, got {vref_volts}")
        self._controller = controller
        self._channel = channel
        self._vref_volts = vref_volts

    @property
    def channel(self) -> int:
        return self._channel

    def read_raw(self) -> int:
        """Return raw integer ADC count from the controller."""
        return self._controller.read_adc_raw(self._channel)

    def read(self) -> AnalogChannelReading:
        """Return raw ADC count and voltage estimate (``raw * vref / 1024``)."""
        raw = self.read_raw()
        voltage = raw * (self._vref_volts / ADC_RESOLUTION_COUNTS)
        return AnalogChannelReading(channel=self._channel, raw=raw, voltage=voltage)


class CalibratedAnalogSensor:
    """Shared base for analog sensors separating raw counts from physical units."""

    def __init__(
        self,
        controller: ControllerInterface,
        config: AnalogSensorConfig,
        *,
        expected_kind: str | None = None,
    ) -> None:
        if expected_kind is not None and config.kind != expected_kind:
            raise ValueError(
                f"Expected sensor kind {expected_kind!r} for {config.name!r}, "
                f"got {config.kind!r}"
            )
        self._controller = controller
        self._config = config
        self._zero_offset_raw = config.zero_offset_raw
        self._calibrated = config.calibrated
        self._warned_uncalibrated = False
        self._logger = get_logger(f"sensors.{config.name}")

    @property
    def config(self) -> AnalogSensorConfig:
        return self._config

    @property
    def calibrated(self) -> bool:
        return self._calibrated

    @property
    def zero_offset_raw(self) -> float:
        return self._zero_offset_raw

    def read_raw(self) -> int:
        """Read unscaled integer count directly from the configured ADC channel."""
        return self._controller.read_adc_raw(self._config.channel)

    def _compute_calibrated(self, raw: int) -> float | None:
        if not self._calibrated:
            if not self._warned_uncalibrated:
                self._logger.warning(
                    "Sensor %r (AD%d) is uncalibrated; returning raw count only.",
                    self._config.name,
                    self._config.channel,
                )
                self._warned_uncalibrated = True
            return None
        return (raw - self._zero_offset_raw) * self._config.scale

    def measure_zero_offset(self, samples: int = 20) -> float:
        """Average ``samples`` stationary raw readings and store as zero offset.

        Does not invent a sensitivity scale factor; ``config.scale`` remains
        whatever was configured.
        """
        if samples <= 0:
            raise ValueError(f"samples must be positive, got {samples}")
        total = sum(self.read_raw() for _ in range(samples))
        self._zero_offset_raw = total / samples
        return self._zero_offset_raw
