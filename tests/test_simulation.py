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
