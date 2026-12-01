"""Tests for analog, battery, gyroscope, and accelerometer sensors."""

import pytest

from khr4.config import AnalogSensorConfig
from khr4.sensors import (
    AccelerometerSensor,
    AnalogInput,
    BatteryMonitor,
    GyroSensor,
)
from khr4.simulation.mock_controller import MockController


def test_battery_monitor_detects_normal_and_low_voltage() -> None:
    ctrl = MockController([0], battery_volts=10.2)
    monitor = BatteryMonitor(ctrl, min_volts=9.3)

    with ctrl:
        reading = monitor.read()
        assert reading.volts == pytest.approx(10.2, abs=0.05)
        assert reading.is_low is False

        ctrl.set_battery_voltage(8.8)
        low_reading = monitor.read()
        assert low_reading.volts == pytest.approx(8.8, abs=0.05)
        assert low_reading.is_low is True


def test_analog_input_reads_raw_and_voltage() -> None:
    ctrl = MockController([0])
    sensor = AnalogInput(ctrl, channel=1, vref_volts=5.0)
    with ctrl:
        ctrl.set_adc_raw(1, 512)
        reading = sensor.read()
        assert reading.channel == 1
        assert reading.raw == 512
        assert reading.voltage == pytest.approx(2.5)


def test_gyro_distinguishes_uncalibrated_from_calibrated() -> None:
    ctrl = MockController([0])
    uncal_cfg = AnalogSensorConfig(name="gyro_pitch", channel=1, kind="gyro", axis="pitch")
    cal_cfg = AnalogSensorConfig(
        name="gyro_roll",
        channel=2,
        kind="gyro",
        axis="roll",
        zero_offset_raw=500.0,
        scale=0.5,
        unit="deg/s",
        calibrated=True,
    )

    with ctrl:
        ctrl.set_adc_raw(1, 520)
        ctrl.set_adc_raw(2, 540)

        uncal_sensor = GyroSensor(ctrl, uncal_cfg)
        uncal = uncal_sensor.read()
        assert uncal.raw == 520
        assert uncal.calibrated is False
        assert uncal.rate_deg_per_s is None
        # Second uncalibrated read does not emit duplicate warning
        assert uncal_sensor.read().rate_deg_per_s is None

        cal = GyroSensor(ctrl, cal_cfg).read()
        assert cal.raw == 540
        assert cal.calibrated is True
        assert cal.rate_deg_per_s == pytest.approx(20.0)


def test_gyro_measure_zero_offset_updates_baseline() -> None:
    ctrl = MockController([0])
    cfg = AnalogSensorConfig(
        name="gyro_pitch",
        channel=1,
        kind="gyro",
        scale=1.0,
        calibrated=True,
    )
    gyro = GyroSensor(ctrl, cfg)
    with ctrl:
        ctrl.set_adc_raw(1, 510)
        offset = gyro.measure_zero_offset(samples=5)
        assert offset == pytest.approx(510.0)
        assert gyro.read().rate_deg_per_s == pytest.approx(0.0)


def test_accelerometer_uncalibrated_and_calibrated() -> None:
    ctrl = MockController([0])
    uncal_cfg = AnalogSensorConfig(
        name="accel_x", channel=3, kind="accelerometer", axis="x"
    )
    cal_cfg = AnalogSensorConfig(
        name="accel_z",
        channel=4,
        kind="accelerometer",
        axis="z",
        zero_offset_raw=512.0,
        scale=0.01,
        unit="g",
        calibrated=True,
    )
    with ctrl:
        ctrl.set_adc_raw(3, 600)
        ctrl.set_adc_raw(4, 612)

        r_uncal = AccelerometerSensor(ctrl, uncal_cfg).read()
        assert r_uncal.raw == 600
        assert r_uncal.acceleration is None
        assert r_uncal.unit == "raw"

        r_cal = AccelerometerSensor(ctrl, cal_cfg).read()
        assert r_cal.raw == 612
        assert r_cal.acceleration == pytest.approx(1.0)
        assert r_cal.unit == "g"


def test_sensor_validation_and_properties() -> None:
    ctrl = MockController([0])
    with pytest.raises(ValueError, match="min_volts"):
        BatteryMonitor(ctrl, min_volts=-1.0)

    with pytest.raises(ValueError, match="ADC channel"):
        AnalogInput(ctrl, channel=99)
    with pytest.raises(ValueError, match="vref_volts"):
        AnalogInput(ctrl, channel=1, vref_volts=0.0)
    ai = AnalogInput(ctrl, channel=2)
    assert ai.channel == 2

    wrong_cfg = AnalogSensorConfig(name="a", channel=1, kind="analog")
    with pytest.raises(ValueError, match="Expected sensor kind"):
        GyroSensor(ctrl, wrong_cfg)

    gyro_cfg = AnalogSensorConfig(
        name="gyro_yaw",
        channel=3,
        kind="gyro",
        zero_offset_raw=100.0,
        calibrated=True,
    )
    gyro = GyroSensor(ctrl, gyro_cfg)
    assert gyro.config == gyro_cfg
    assert gyro.calibrated is True
    assert gyro.zero_offset_raw == 100.0
    with pytest.raises(ValueError, match="samples must be positive"):
        gyro.measure_zero_offset(samples=0)
