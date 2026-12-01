"""Safe connection, servo discovery, and battery telemetry check.

Defaults to simulation mode using ``config/robot.yaml`` and performs read-only
checks only (no servo torque or motion commands).
"""

from __future__ import annotations

import argparse
from collections.abc import Sequence
from pathlib import Path

from khr4 import Robot, configure_logging

DEFAULT_CONFIG_PATH = Path(__file__).resolve().parent.parent / "config" / "robot.yaml"


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Safely connect to KHR-3HV / RCB-4HV (or simulation) and read telemetry."
    )
    parser.add_argument(
        "--config",
        type=Path,
        default=DEFAULT_CONFIG_PATH,
        help="Path to robot YAML configuration (default: config/robot.yaml).",
    )
    parser.add_argument(
        "--log-level",
        default="INFO",
        help="Logging level (default: INFO).",
    )
    return parser


def run_connection_test(config_path: Path = DEFAULT_CONFIG_PATH) -> dict[str, object]:
    """Connect, discover ICS servo slots, and read battery/angle telemetry."""
    with Robot.from_config(config_path) as robot:
        discovered_slots = robot.discover_servos()
        battery = robot.read_battery()
        pio = robot.read_pio()
        angles = robot.get_angles()

        print(f"Robot: {robot.config.name} | mode={robot.mode} | backend={robot.controller.backend_name}")
        print(f"Calibrated: {robot.config.calibrated}")
        print(f"Discovered ICS slots ({len(discovered_slots)}): {discovered_slots}")
        print(f"Battery voltage (AD0): {battery.volts:.2f} V (low={battery.is_low})")
        print(f"PIO bitmask: 0x{pio:03X}")
        print("Configured joint angles (deg):")
        for joint_name, angle_deg in angles.items():
            servo = robot.get_servo(joint_name)
            print(f"  - {joint_name} (slot {servo.ics_slot}): {angle_deg:+.2f} deg")

        return {
            "mode": robot.mode,
            "backend": robot.controller.backend_name,
            "discovered_slots": discovered_slots,
            "battery_volts": battery.volts,
            "battery_low": battery.is_low,
            "pio": pio,
            "angles": angles,
        }


def main(argv: Sequence[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    configure_logging(args.log_level)
    run_connection_test(args.config)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
