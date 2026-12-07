"""Command line: `menuconfig` and `monitor` (ros2 run dharma_console <name>)."""

from __future__ import annotations

import argparse
import curses
import os
import sys
import time

from dharma_console.core.monitor.panels import build_panels, watches
from dharma_console.core.monitor.report import report_text
from dharma_console.core.monitor.system import system_lines
from dharma_console.core.params import ParamsError
from dharma_console.core.product import Product, ProductError, load_product

PRODUCT_ENV = 'DHARMA_CONSOLE_PRODUCT'
ONCE_WAIT_SEC = 3.0


def parser() -> argparse.ArgumentParser:
    """Return the argument parser of both commands."""
    p = argparse.ArgumentParser(description='Dharma console: menuconfig and monitor.')
    p.add_argument('mode', choices=('menuconfig', 'monitor'))
    p.add_argument('--product', default=os.environ.get(PRODUCT_ENV, ''), help='product file')
    p.add_argument('--site', default='', help='site parameter file to edit')
    p.add_argument('--env', default='', help='env file to edit')
    p.add_argument('--env-example', default='', help='documented env example file')
    p.add_argument('--layer', action='append', default=[], help='extra parameter file below')
    p.add_argument('--restart', default='', help='command that restarts the stack')
    p.add_argument('--ns', default='', help='namespace of the stack')
    p.add_argument('--once', action='store_true', help='monitor: print a report and exit')
    p.add_argument('--no-monitor', action='store_true', help='menuconfig without the monitor')
    return p


def product_of(args) -> Product:
    """Return the product file with the command line on top."""
    product = load_product(args.product)
    return product.with_overrides(
        site_file=args.site,
        env_file=args.env,
        env_example=args.env_example,
        layers=tuple(args.layer),
        restart=args.restart,
        namespace=args.ns,
    )


def share_dir(package: str) -> str:
    """Return a package's share directory ('' when it is not installed)."""
    from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

    try:
        return get_package_share_directory(package)
    except PackageNotFoundError:
        return ''


def wildcard_sections() -> bool:
    """Return True when this distro matches a '/**/<node>' section (not on Foxy)."""
    from dharma_utils.ros.launch import WILDCARD_SECTIONS

    return WILDCARD_SECTIONS


def run_config(product: Product, with_monitor: bool) -> int:
    """Open menuconfig (Tab switches to the monitor when ROS is available)."""
    from dharma_console.core.session import open_session
    from dharma_console.tui.app import App
    from dharma_console.tui.config_screen import ConfigScreen

    session = open_session(product, share_dir, wildcard=wildcard_sections())
    for problem in session.problems:
        print(f'warning: {problem}', file=sys.stderr)
    listener = _try_listener(product) if with_monitor else None
    try:
        monitor = _monitor_screen(product, listener)
        curses.wrapper(App(ConfigScreen(session), monitor, 'config').run)
    finally:
        _close(listener)
    return 0


def run_monitor(product: Product, once: bool) -> int:
    """Open the monitor, or print one report (once)."""
    listener = _listener(product)
    try:
        if once:
            time.sleep(ONCE_WAIT_SEC)
            panels = build_panels(
                product,
                listener.received(),
                system_lines(listener.system()),
                listener.logs(),
                time.monotonic(),
            )
            print(report_text(product, panels, listener.logs()), end='')
            return 0
        from dharma_console.tui.app import App

        curses.wrapper(App(None, _monitor_screen(product, listener), 'monitor').run)
    finally:
        _close(listener)
    return 0


def _listener(product: Product):
    import rclpy

    from dharma_console.ros.listener import Listener

    rclpy.init(args=None)
    listener = Listener(watches(product), product.namespace)
    for problem in listener.problems:
        print(f'warning: {problem}', file=sys.stderr)
    return listener


def _try_listener(product: Product):
    """Return a listener, or None when ROS is not available (menuconfig works without)."""
    try:
        return _listener(product)
    except (ImportError, RuntimeError) as error:
        print(f'warning: no monitor ({error})', file=sys.stderr)
        return None


def _monitor_screen(product: Product, listener):
    if listener is None:
        return None
    from dharma_console.tui.monitor_screen import MonitorScreen

    return MonitorScreen(product, listener)


def _close(listener) -> None:
    if listener is None:
        return
    import rclpy

    listener.close()
    if rclpy.ok():
        rclpy.shutdown()


def main(argv: list[str] | None = None) -> int:
    """Parse the arguments and run a command; 1 with a readable error."""
    os.environ.setdefault('ESCDELAY', '25')
    args = parser().parse_args(argv)
    try:
        product = product_of(args)
        if args.mode == 'monitor':
            return run_monitor(product, args.once)
        return run_config(product, with_monitor=not args.no_monitor)
    except (ProductError, ParamsError, OSError) as error:
        print(f'error: {error}', file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130


def menuconfig() -> None:
    """Entry point of `menuconfig`."""
    sys.exit(main(['menuconfig', *sys.argv[1:]]))


def monitor() -> None:
    """Entry point of `monitor`."""
    sys.exit(main(['monitor', *sys.argv[1:]]))
