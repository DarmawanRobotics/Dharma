"""
Logging for Dharma nodes and tools.

    log = get_logger('mapper')
    log.info('scan integrated', points=1200, age_ms=35.2)
    log.warning('LiDAR slow', hz=6.1, throttle=5.0)

DHARMA_LOG_LEVEL sets the console level, DHARMA_LOG_DIR adds rotated <name>.jsonl files.
"""

from __future__ import annotations

import os

from dharma_utils.log.logger import LEVELS, Logger, Record
from dharma_utils.log.sinks import ConsoleSink, JsonlSink, RosSink, Sink

_files: dict[str, JsonlSink] = {}


def _level() -> str:
    level = os.environ.get('DHARMA_LOG_LEVEL', 'info').lower()
    return level if level in LEVELS else 'info'


def file_sinks(name: str) -> list[Sink]:
    """Return the JSON lines sink for name when DHARMA_LOG_DIR is set."""
    directory = os.environ.get('DHARMA_LOG_DIR', '')
    if not directory:
        return []
    stem = name.strip('/').replace('/', '.')
    path = os.path.join(os.path.expanduser(directory), f'{stem}.jsonl')
    if path not in _files:
        _files[path] = JsonlSink(path)
    return [_files[path]]


def get_logger(name: str) -> Logger:
    """Return a logger printing to the console (and to a file with DHARMA_LOG_DIR)."""
    return Logger(name, [ConsoleSink(_level()), *file_sinks(name)])


def ros_logger(name: str, rclpy_logger) -> Logger:
    """Return a logger for a node: rclpy (console and /rosout), plus the optional file."""
    return Logger(name, [RosSink(rclpy_logger), *file_sinks(name)])


__all__ = [
    'ConsoleSink',
    'JsonlSink',
    'Logger',
    'Record',
    'RosSink',
    'Sink',
    'file_sinks',
    'get_logger',
    'ros_logger',
]
