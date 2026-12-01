"""Tests for MockController simulation backend."""

from pathlib import Path

import pytest

from khr4.config import RobotConfig
from khr4.exceptions import (
    CommunicationTimeoutError,
    ControllerConnectionError,
    ControllerError,
)
from khr4.simulation.mock_controller import MockController


class FakeClock:
    def __init__(self, initial: float = 0.0) -> None:
        self.now = initial

    def __call__(self) -> float:
        return self.now

    def advance(self, seconds: float) -> None:
        self.now += seconds


def test_requires_connection_before_commands() -> None:
    ctrl = MockController([0, 2])
    assert ctrl.is_connected is False
    with pytest.raises(ControllerConnectionError):
        ctrl.discover_servos()


def test_context_manager_connects_and_disconnects() -> None:
    ctrl = MockController([0, 2])
    with ctrl:
        assert ctrl.is_connected is True
        assert ctrl.discover_servos() == [0, 2]
    assert ctrl.is_connected is False


def test_set_angles_requires_torque_hold() -> None:
    ctrl = MockController([0], instant_move=True)
    with ctrl:
        with pytest.raises(ControllerError, match="torque is OFF"):
            ctrl.set_angles({0: 15.0}, duration_s=0.5)
        ctrl.hold([0])
        ctrl.set_angles({0: 15.0}, duration_s=0.5)
        assert ctrl.get_angles([0]) == {0: 15.0}


def test_interpolated_angles_over_virtual_clock() -> None:
    clock = FakeClock(100.0)
    ctrl = MockController([0, 2], clock=clock)
    with ctrl:
        ctrl.hold([0, 2])
        ctrl.set_angles({0: 40.0, 2: -20.0}, duration_s=2.0)

        assert ctrl.is_moving() is True
        assert ctrl.get_angles([0, 2]) == pytest.approx({0: 0.0, 2: 0.0})

        clock.advance(1.0)
        assert ctrl.is_moving() is True
        assert ctrl.get_angles([0, 2]) == pytest.approx({0: 20.0, 2: -10.0})

        clock.advance(1.0)
        assert ctrl.is_moving() is False
        assert ctrl.get_angles([0, 2]) == pytest.approx({0: 40.0, 2: -20.0})


def test_emergency_stop_halts_motion_and_frees_servos() -> None:
    clock = FakeClock(0.0)
    ctrl = MockController([0, 2], clock=clock)
    with ctrl:
        ctrl.hold([0, 2])
        ctrl.set_angles({0: 60.0}, duration_s=2.0)
        clock.advance(0.5)  # 25% of 60 deg = 15 deg

        ctrl.emergency_stop()
        assert ctrl.is_moving() is False
        assert ctrl.get_angles([0])[0] == pytest.approx(15.0)
        states = ctrl.get_servo_states()
        assert states[0].torque_enabled is False
        assert states[2].torque_enabled is False


def test_adc_battery_and_pio_readings() -> None:
    ctrl = MockController([0], battery_volts=9.9)
    with ctrl:
        assert ctrl.read_battery_voltage() == pytest.approx(9.9, abs=0.05)
        ctrl.set_adc_raw(1, 512)
        assert ctrl.read_adc_raw(1) == 512
        ctrl.set_pio(0b10101)
        assert ctrl.read_pio() == 0b10101


def test_timeout_and_disconnect_fault_injection() -> None:
    ctrl = MockController([0])
    with ctrl:
        ctrl.inject_timeout()
        with pytest.raises(CommunicationTimeoutError):
            ctrl.get_angles()
        # Subsequent call recovers
        assert ctrl.get_angles() == {0: 0.0}

        ctrl.simulate_disconnect()
        with pytest.raises(ControllerConnectionError):
            ctrl.get_angles()


def test_mock_controller_from_robot_yaml() -> None:
    repo_root = Path(__file__).resolve().parent.parent
    cfg = RobotConfig.from_yaml(repo_root / "config" / "robot.yaml")
    ctrl = MockController.from_config(cfg, instant_move=True)
    with ctrl:
        slots = ctrl.discover_servos()
        assert len(slots) == len(cfg.servos)
        assert ctrl.backend_name == "simulation"


def test_mock_controller_from_config_applies_reversed_and_trim_to_initial_angles() -> None:
    from khr4.hardware.servo import Servo

    cfg = RobotConfig.from_dict(
        {
            "servos": {
                "right_elbow": {
                    "ics_id": 3,
                    "sio": 1,
                    "neutral_deg": 10.0,
                    "trim_deg": 2.0,
                    "reversed": True,
                }
            }
        }
    )
    ctrl = MockController.from_config(cfg, instant_move=True)
    servo = Servo(cfg.servos["right_elbow"], ctrl)
    with ctrl:
        assert ctrl.get_angles([servo.ics_slot])[servo.ics_slot] == pytest.approx(-12.0)
        assert servo.read_angle() == pytest.approx(10.0)


def test_mock_controller_validation_history_and_wait_interpolation() -> None:
    from khr4.simulation.mock_controller import _MockServoSlot

    # Zero-span edge case on _MockServoSlot
    slot_state = _MockServoSlot(
        ics_slot=0,
        target_deg=12.0,
        move_start_time=5.0,
        move_end_time=5.0,
    )
    assert slot_state.current_angle(4.0) == pytest.approx(12.0)

    with pytest.raises(ValueError, match="ICS slot must be"):
        MockController([99])

    ctrl_disc = MockController([0])
    ctrl_disc.emergency_stop()

    instant_ctrl = MockController([0], instant_move=True)
    with instant_ctrl:
        instant_ctrl.hold([0])
        assert instant_ctrl.wait_interpolation() is True

    clock = FakeClock(10.0)
    ctrl = MockController([0], clock=clock)
    with ctrl:
        ctrl.hold([0])
        ctrl.set_angles({}, duration_s=0.5)
        with pytest.raises(ValueError, match="duration_s"):
            ctrl.set_angles({0: 10.0}, duration_s=-0.1)
        with pytest.raises(ValueError, match="outside"):
            ctrl.set_angles({0: 200.0}, duration_s=0.1)
        with pytest.raises(ValueError, match="speed must be"):
            ctrl.set_servo_parameters([0], speed=0)
        with pytest.raises(ValueError, match="stretch must be"):
            ctrl.set_servo_parameters([0], stretch=200)
        with pytest.raises(ValueError, match="ADC channel"):
            ctrl.read_adc_raw(99)
        with pytest.raises(ValueError, match="ADC channel"):
            ctrl.set_adc_raw(99, 0)
        with pytest.raises(ValueError, match="ADC raw value"):
            ctrl.set_adc_raw(1, 2000)
        with pytest.raises(ValueError, match="Battery voltage"):
            ctrl.set_battery_voltage(-1.0)
        with pytest.raises(ValueError, match="PIO bitmask"):
            ctrl.set_pio(0x400)

        ctrl.set_angles({0: 20.0}, duration_s=1.0)
        assert ctrl.wait_interpolation(timeout_s=0.0) is False

        # Real-time wait_interpolation polling until completion (both deadline=None and timeout)
        real_ctrl = MockController([0])
        with real_ctrl:
            real_ctrl.hold([0])
            real_ctrl.set_servo_parameters([0], speed=35)
            real_ctrl.set_servo_parameters([0], stretch=75)
            real_ctrl.set_angles({0: 10.0}, duration_s=0.01)
            assert real_ctrl.wait_interpolation(timeout_s=None) is True
            real_ctrl.set_angles({0: 0.0}, duration_s=0.01)
            assert real_ctrl.wait_interpolation(timeout_s=1.0) is True
            assert len(real_ctrl.command_history) >= 3
