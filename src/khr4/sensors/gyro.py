"""Gyroscope sensor wrapper for analog gyros (e.g. Kondo KRG-4) on RCB-4 AD ports."""

from __future__ import annotations

from dataclasses import dataclass

from khr4.config import AnalogSensorConfig
from khr4.hardware.controller_interface import ControllerInterface
from khr4.sensors.analog import CalibratedAnalogSensor


@dataclass(frozen=True, slots=True)
class GyroReading:
    """Single-axis gyroscope reading distinguishing raw counts from deg/s."""

    name: str
    channel: int
    axis: str | None
    raw: int
    rate_deg_per_s: float | None
    calibrated: bool


class GyroSensor(CalibratedAnalogSensor):
    """Reads an analog gyroscope (such as a KRG-4) connected to AD1..AD10."""

    def __init__(
        self,
        controller: ControllerInterface,
        config: AnalogSensorConfig,
    ) -> None:
        super().__init__(controller, config, expected_kind="gyro")

    def read(self) -> GyroReading:
        """Return both raw ADC value and calibrated angular rate (if calibrated)."""
        raw = self.read_raw()
        rate = self._compute_calibrated(raw)
        return GyroReading(
            name=self._config.name,
            channel=self._config.channel,
            axis=self._config.axis,
            raw=raw,
            rate_deg_per_s=rate,
            calibrated=self._calibrated,
        )
