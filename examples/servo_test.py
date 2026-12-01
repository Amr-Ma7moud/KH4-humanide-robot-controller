"""Conservative single-joint servo test (simulation mode by default).

Holds only the selected joint, moves gently by a small angle, returns to its
neutral position, and releases torque cleanly.
"""

from __future__ import annotations

import argparse
from collections.abc import Sequence
from pathlib import Path

from khr4 import Robot, configure_logging

DEFAULT_CONFIG_PATH = Path(__file__).resolve().parent.parent / "config" / "robot.yaml"


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Run a conservative single-joint servo motion test."
    )
    parser.add_argument(
        "--config",
        type=Path,
        default=DEFAULT_CONFIG_PATH,
        help="Path to robot YAML configuration (default: config/robot.yaml).",
    )
    parser.add_argument(
        "--joint",
        default="head_pan",
        help="Logical joint name to test (default: head_pan).",
    )
    parser.add_argument(
        "--angle",
        type=float,
        default=15.0,
        help="Conservative test target angle in degrees (default: 15.0).",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=0.5,
        help="Move duration in seconds (default: 0.5).",
    )
    parser.add_argument(
        "--log-level",
        default="INFO",
        help="Logging level (default: INFO).",
    )
    return parser


def run_servo_test(
    config_path: Path = DEFAULT_CONFIG_PATH,
    *,
    joint: str = "head_pan",
    angle_deg: float = 15.0,
    duration_s: float = 0.5,
) -> dict[str, float]:
    """Execute a conservative single-joint move-and-return test."""
    robot = Robot.from_config(config_path)
    servo = robot.get_servo(joint)
    servo.validate_angle(angle_deg)

    robot.connect()
    try:
        initial_angle = robot.get_angles([joint])[joint]
        print(f"Testing joint {joint!r} (slot {servo.ics_slot}) in {robot.mode} mode")
        print(f"Initial angle: {initial_angle:+.2f} deg -> target: {angle_deg:+.2f} deg")

        robot.hold([joint])
        robot.move_to({joint: angle_deg}, duration_s=duration_s)
        reached_angle = robot.get_angles([joint])[joint]
        print(f"Reached angle: {reached_angle:+.2f} deg")

        robot.move_to({joint: servo.neutral_deg}, duration_s=duration_s)
        final_angle = robot.get_angles([joint])[joint]
        print(f"Returned to neutral: {final_angle:+.2f} deg")

        return {
            "initial_deg": initial_angle,
            "reached_deg": reached_angle,
            "final_deg": final_angle,
        }
    except KeyboardInterrupt:
        robot.emergency_stop("Interrupted by user during servo_test")
        raise
    finally:
        if robot.is_connected:
            robot.disconnect(free_on_disconnect=True)


def main(argv: Sequence[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    configure_logging(args.log_level)
    run_servo_test(
        args.config,
        joint=args.joint,
        angle_deg=args.angle,
        duration_s=args.duration,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
