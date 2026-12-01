"""Tests for logging configuration utilities."""

import logging
from pathlib import Path

import pytest

from khr4.utils.logging import configure_logging, get_logger


def test_get_logger_namespacing() -> None:
    assert get_logger().name == "khr4"
    assert get_logger("khr4.safety").name == "khr4.safety"
    assert get_logger("motion").name == "khr4.motion"


def test_configure_logging_is_idempotent(tmp_path: Path) -> None:
    root_khr4 = logging.getLogger("khr4")
    prev_level = root_khr4.level
    prev_propagate = root_khr4.propagate
    prev_handlers = list(root_khr4.handlers)
    try:
        log_path = tmp_path / "logs" / "khr4.log"
        logger = configure_logging(level="DEBUG", log_file=log_path)
        assert logger.level == logging.DEBUG
        assert len(logger.handlers) == 2

        logger = configure_logging(level=logging.WARNING, log_file=None)
        assert logger.level == logging.WARNING
        assert len(logger.handlers) == 1

        logger = configure_logging(level="INFO", log_file=log_path)
        assert logger.level == logging.INFO
        assert len(logger.handlers) == 2

        logger.info("hello khr4")
        for handler in logger.handlers:
            handler.flush()
        assert "hello khr4" in log_path.read_text(encoding="utf-8")
    finally:
        for handler in list(root_khr4.handlers):
            root_khr4.removeHandler(handler)
            handler.close()
        for handler in prev_handlers:
            root_khr4.addHandler(handler)
        root_khr4.setLevel(prev_level)
        root_khr4.propagate = prev_propagate


def test_configure_logging_rejects_unknown_level() -> None:
    with pytest.raises(ValueError, match="Unknown logging level"):
        configure_logging(level="NOT_A_LEVEL")
