"""A configuration error at start ends the launch instead of a respawn loop (S1)."""

from __future__ import annotations

import sys

from dharma_utils.config import ConfigError
from dharma_utils.ros import run

EXIT_CONFIG = 78
"""Exit code of a node that refused its configuration at start (EX_CONFIG of sysexits.h)."""


def run_or_exit(node_factory, **kwargs):
    """Run the node; a ConfigError while it starts exits with EXIT_CONFIG and the message."""
    try:
        run(node_factory, **kwargs)
    except ConfigError as error:
        print(f'configuration error: {error}', file=sys.stderr, flush=True)
        raise SystemExit(EXIT_CONFIG) from None


def stop_on_config_error(action):
    """Return the launch handler that shuts the launch down when action exits with EXIT_CONFIG."""
    from launch.actions import RegisterEventHandler, Shutdown
    from launch.event_handlers import OnProcessExit

    def on_exit(event, context):
        if event.returncode == EXIT_CONFIG:
            return [Shutdown(reason=f'{event.action.name}: configuration error, see above')]
        return None

    return RegisterEventHandler(OnProcessExit(target_action=action, on_exit=on_exit))
