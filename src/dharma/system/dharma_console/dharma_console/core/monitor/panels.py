"""What the monitor watches and how the received messages become panels."""

from __future__ import annotations

from dataclasses import dataclass
import time
from typing import Any, Callable

from dharma_console.core.monitor import status
from dharma_console.core.monitor.generic import diagnostics, generic
from dharma_console.core.monitor.text import Line, PanelView
from dharma_console.core.product import Product

IFACES = 'dharma_interfaces/msg/'
LOG_LEVELS = {10: 'DEBUG', 20: 'INFO', 30: 'WARN', 40: 'ERROR', 50: 'FATAL'}


@dataclass(frozen=True)
class Watch:
    """A subscribed topic: message type and QoS (latched, sensor or default)."""

    topic: str
    type: str
    qos: str = 'latched'


@dataclass(frozen=True)
class Received:
    """The newest message of a topic and when it arrived (monotonic seconds)."""

    msg: Any
    at: float


@dataclass(frozen=True)
class LogLine:
    """One /rosout message."""

    stamp: float
    level: int
    node: str
    text: str


DHARMA = (
    ('control/status', 'ControlStatus', status.control),
    ('navigation/status', 'NavigationStatus', status.navigation),
    ('planner/status', 'PlannerStatus', status.planner),
    ('docking/status', 'DockingStatus', status.docking),
    ('localization/status', 'LocalizationStatus', status.localization),
    ('odometry/status', 'OdometryStatus', status.odometry),
    ('odometry/trip', 'TripStatus', status.trip),
    ('site/status', 'SiteStatus', status.site),
    ('health/status', 'HealthStatus', status.health),
)
LAYOUT = (
    ('Robot', ('control/status', 'battery')),
    ('Navigation', ('navigation/status', 'planner/status', 'docking/status')),
    ('Localization', ('localization/status', 'odometry/status', 'odometry/trip', 'site/status')),
    ('Health', ('health/status', 'diagnostics')),
)


def watches(product: Product) -> list[Watch]:
    """Return every topic the monitor subscribes to."""
    out = [Watch(topic, IFACES + kind) for topic, kind, _ in DHARMA]
    out.append(Watch('diagnostics', 'diagnostic_msgs/msg/DiagnosticArray', 'default'))
    out.append(Watch(product.battery_topic, 'sensor_msgs/msg/BatteryState', 'sensor'))
    out += [Watch(p.topic, p.type, 'latched') for p in product.panels]
    return out


def formatters(product: Product) -> dict[str, Callable[[Any], list[Line]]]:
    """Return topic -> line formatter."""
    out = {topic: fmt for topic, _, fmt in DHARMA}
    out['diagnostics'] = diagnostics
    out['battery'] = status.battery
    out.update({p.topic: generic for p in product.panels})
    return out


def build_panels(
    product: Product,
    received: dict[str, Received],
    system: list[Line],
    logs: list[LogLine],
    now: float,
) -> list[PanelView]:
    """Return the panels in display order."""
    fmts = formatters(product)
    alias = {'battery': product.battery_topic}
    panels = []
    for title, topics in LAYOUT:
        lines = []
        for topic in topics:
            got = received.get(alias.get(topic, topic))
            if got is not None:
                lines += fmts[topic](got.msg)
        if title == 'Health' and 'diagnostics' in received:
            lines = [ln for ln in lines if not ln.text.startswith('- ')]
        panels.append(PanelView(title, tuple(lines) or (Line('no status yet', 'dim'),)))
    panels.append(PanelView('System', tuple(system)))
    for panel in product.panels:
        got = received.get(panel.topic)
        lines = tuple(generic(got.msg)) if got else (Line('no message yet', 'dim'),)
        note = f'{now - got.at:.0f} s ago' if got else ''
        panels.append(PanelView(panel.title, lines, note))
    panels.append(PanelView('Warnings', tuple(log_lines(logs))))
    return panels


def log_lines(logs: list[LogLine], limit: int = 8) -> list[Line]:
    """Return the newest warnings and errors, newest last."""
    bad = [log for log in logs if log.level >= 30][-limit:]
    if not bad:
        return [Line('none', 'ok')]
    out = []
    for log in bad:
        level = 'error' if log.level >= 40 else 'warn'
        out.append(Line(f'{_clock(log.stamp)} {log.node}: {log.text}', level))
    return out


def _clock(stamp: float) -> str:
    return time.strftime('%H:%M:%S', time.localtime(stamp))
