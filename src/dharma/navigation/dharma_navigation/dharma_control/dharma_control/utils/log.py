"""
Node logger whose ROS sink never raises.

rclpy caches the severity per call site and raises ValueError when one call site logs at another
level ("Logger severity cannot be changed between calls"). dharma_utils.log.RosSink calls every
level from one line, so mixing info and error raises inside the callback that logs. Here every
level has its own call site; a failing sink is swallowed, logging must never stop the mux.
"""

from __future__ import annotations

from dharma_utils.log import Logger, Record, Sink, file_sinks


class LevelRosSink(Sink):
    """Forward records to an rclpy logger, one call site per level."""

    def __init__(self, ros_logger, level: str = 'debug'):
        super().__init__(level)
        self.ros_logger = ros_logger

    def write(self, record: Record):
        """Log through rclpy without letting a logging error escape."""
        text, log = record.text(), self.ros_logger
        try:
            if record.level == 'debug':
                log.debug(text)
            elif record.level == 'info':
                log.info(text)
            elif record.level == 'warning':
                log.warning(text)
            elif record.level == 'error':
                log.error(text)
            else:
                log.fatal(text)
        except Exception:
            pass


def node_logger(name: str, ros_logger) -> Logger:
    """Return a structured logger for a node (rclpy console and /rosout, optional file)."""
    return Logger(name, [LevelRosSink(ros_logger), *file_sinks(name)])
