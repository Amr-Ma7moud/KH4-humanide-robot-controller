"""End-to-end starter motion example runnable in simulation without hardware.

Flow: ``Robot.from_config`` -> ``connect`` -> ``hold`` -> ``wave.execute(robot)`` -> ``disconnect``.
"""

from __future__ import annotations

import argparse
from collections.abc import Sequence
from pathlib import Path

from khr4 import MotionStatus, Robot, configure_logging
from khr4.motions import bow, stand, wave

DEFAULT_CONFIG_PATH = Path(__file__).resolve().parent.parent / "config" / "robot.yaml"


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Execute starter humanoid motions (simulation by default)."
    )
    parser.add_argument(
        "--config",
        type=Path,
        default=DEFAULT_CONFIG_PATH,
        help="Path to robot YAML configuration (default: config/robot.yaml).",
    )
    parser.add_argument(
        "--motion",
        choices=("wave", "bow", "stand", "all"),
        default="wave",
        help="Starter motion sequence to run (default: wave).",
    )
    parser.add_argument(
        "--time-scale",
        type=float,
        default=1.0,
        help="Duration multiplier (> 0; e.g., 0.5 for faster simulation).",
    )
    parser.add_argument(
        "--log-level",
        default="INFO",
        help="Logging level (default: INFO).",
    )
    return parser


def run_wave_motion(
    config_path: Path = DEFAULT_CONFIG_PATH,
    *,
    motion_name: str = "wave",
    time_scale: float = 1.0,
) -> MotionStatus:
    """Run ``wave`` (or another starter motion) cleanly on ``Robot``."""
    sequences = {
        "stand": stand,
        "wave": wave,
        "bow": bow,
        "all": stand + wave + bow + stand,
    }
    if motion_name not in sequences:
        raise ValueError(f"Unknown motion {motion_name!r}; expected one of {sorted(sequences)}")
    selected = sequences[motion_name]
    if time_scale != 1.0:
        selected = selected.scaled(time_scale, name=selected.name)

    robot = Robot.from_config(config_path)
    robot.connect()
    try:
        print(f"Connected ({robot.mode} mode). Enabling torque and moving to ready pose...")
        robot.hold()
        stand.scaled(time_scale, name="stand").execute(robot)

        print(f"Executing {selected.name!r} ({len(selected)} frames, {selected.total_duration_s:.2f} s)...")
        status = selected.execute(robot)
        print(f"Finished {selected.name!r}: state={status.state}, steps={status.current_step}/{status.total_steps}")
        return status
    except KeyboardInterrupt:
        robot.emergency_stop("Interrupted by user during wave_motion")
        raise
    finally:
        if robot.is_connected:
            robot.disconnect(free_on_disconnect=True)


def main(argv: Sequence[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    configure_logging(args.log_level)
    run_wave_motion(
        args.config,
        motion_name=args.motion,
        time_scale=args.time_scale,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
