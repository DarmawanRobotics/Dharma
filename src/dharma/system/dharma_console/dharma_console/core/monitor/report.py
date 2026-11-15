"""A plain text report of everything the monitor shows, to send to whoever debugs the robot."""

from __future__ import annotations

import os
import platform
import subprocess
import time

from dharma_console.core.monitor.panels import LOG_LEVELS, LogLine
from dharma_console.core.monitor.text import PanelView
from dharma_console.core.product import Product

COMMAND_TIMEOUT_SEC = 10.0
MARKS = {'error': '!!', 'warn': '! ', 'ok': '  ', 'info': '  ', 'dim': '  '}


def report_text(product: Product, panels: list[PanelView], logs: list[LogLine]) -> str:
    """Return the report: panels, every received log line and the product's commands."""
    out = [
        f'{product.title} report, {time.strftime("%Y-%m-%d %H:%M:%S %Z")}',
        f'host {platform.node()}, ROS {os.environ.get("ROS_DISTRO", "?")}, '
        f'domain {os.environ.get("ROS_DOMAIN_ID", "0")}',
        '',
    ]
    for panel in panels:
        note = f' ({panel.note})' if panel.note else ''
        out.append(f'== {panel.title}{note}')
        out += [f'{MARKS.get(line.level, "  ")}{line.text}' for line in panel.lines]
        out.append('')
    out.append('== Log (newest last)')
    for log in logs:
        stamp = time.strftime('%H:%M:%S', time.localtime(log.stamp))
        level = LOG_LEVELS.get(log.level, str(log.level))
        out.append(f'{stamp} {level:5} {log.node}: {log.text}')
    for command in product.report_commands:
        out += ['', f'== $ {command}', run(command)]
    return '\n'.join(out) + '\n'


def run(command: str) -> str:
    """Return a shell command's output (errors included), or why it did not run."""
    try:
        done = subprocess.run(
            command,
            shell=True,
            capture_output=True,
            text=True,
            timeout=COMMAND_TIMEOUT_SEC,
            check=False,
        )
    except (OSError, subprocess.TimeoutExpired) as error:
        return f'(failed: {error})'
    return (done.stdout + done.stderr).rstrip()


def write_report(directory: str, title: str, text: str) -> str:
    """Write the report to <directory>/<title>-report-<time>.txt; return the path."""
    directory = os.path.expanduser(os.path.expandvars(directory or '~'))
    os.makedirs(directory, exist_ok=True)
    name = f'{title.lower().replace(" ", "-")}-report-{time.strftime("%Y%m%d-%H%M%S")}.txt'
    path = os.path.join(directory, name)
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text)
    return path
