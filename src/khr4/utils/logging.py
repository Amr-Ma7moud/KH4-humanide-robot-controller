"""Cross-platform structured logging setup for khr4."""

from __future__ import annotations

import logging
from pathlib import Path

DEFAULT_LOG_FORMAT = "%(asctime)s | %(levelname)-8s | %(name)s | %(message)s"
DEFAULT_DATE_FORMAT = "%Y-%m-%d %H:%M:%S"


def get_logger(name: str = "khr4") -> logging.Logger:
    """Return a logger namespaced under ``khr4``."""
    if name == "khr4" or name.startswith("khr4."):
        return logging.getLogger(name)
    return logging.getLogger(f"khr4.{name}")


def _parse_level(level: int | str) -> int:
    if isinstance(level, int):
        return level
    normalized = level.strip().upper()
    mapping = logging.getLevelNamesMapping()
    if normalized not in mapping:
        raise ValueError(f"Unknown logging level: {level!r}")
    return mapping[normalized]


def configure_logging(
    level: int | str = "INFO",
    log_file: str | Path | None = None,
    fmt: str = DEFAULT_LOG_FORMAT,
    datefmt: str = DEFAULT_DATE_FORMAT,
) -> logging.Logger:
    """Configure the root ``khr4`` logger idempotently.

    Removes previously attached handlers on the ``khr4`` logger so repeated
    calls do not duplicate log lines.
    """
    logger = logging.getLogger("khr4")
    parsed_level = _parse_level(level)
    logger.setLevel(parsed_level)
    logger.propagate = False

    for existing in list(logger.handlers):
        logger.removeHandler(existing)
        existing.close()

    formatter = logging.Formatter(fmt=fmt, datefmt=datefmt)

    stream_handler = logging.StreamHandler()
    stream_handler.setLevel(parsed_level)
    stream_handler.setFormatter(formatter)
    logger.addHandler(stream_handler)

    if log_file is not None:
        log_path = Path(log_file)
        log_path.parent.mkdir(parents=True, exist_ok=True)
        file_handler = logging.FileHandler(log_path, encoding="utf-8")
        file_handler.setLevel(parsed_level)
        file_handler.setFormatter(formatter)
        logger.addHandler(file_handler)

    return logger
