"""Accelerometer sensor wrapper for analog accelerometers on RCB-4 AD ports."""

from __future__ import annotations

from dataclasses import dataclass

from khr4.config import AnalogSensorConfig
from khr4.hardware.controller_interface import ControllerInterface
from khr4.sensors.analog import CalibratedAnalogSensor


@dataclass(frozen=True, slots=True)
class AccelerometerReading:
    """Single-axis accelerometer reading distinguishing raw counts from physical units."""

    name: str
    channel: int
    axis: str | None
    raw: int
    acceleration: float | None
    unit: str
    calibrated: bool


class AccelerometerSensor(CalibratedAnalogSensor):
    """Reads an analog accelerometer axis connected to AD1..AD10."""

    def __init__(
        self,
        controller: ControllerInterface,
        config: AnalogSensorConfig,
    ) -> None:
        super().__init__(controller, config, expected_kind="accelerometer")

    def read(self) -> AccelerometerReading:
        """Return raw ADC value and calibrated acceleration (if calibrated)."""
        raw = self.read_raw()
        accel = self._compute_calibrated(raw)
        return AccelerometerReading(
            name=self._config.name,
            channel=self._config.channel,
            axis=self._config.axis,
            raw=raw,
            acceleration=accel,
            unit=self._config.unit if self._calibrated else "raw",
            calibrated=self._calibrated,
        )
