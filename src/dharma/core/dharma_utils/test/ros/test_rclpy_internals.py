"""The rclpy internals dharma_utils depends on: these tests fail when rclpy moves one."""

from __future__ import annotations

import ast
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import threading
import time

import pytest
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import Executor, MultiThreadedExecutor, TimeoutException
from rclpy.parameter import Parameter
from std_msgs.msg import String

from dharma_utils.ros import DharmaNode, compat
from dharma_utils.testing import Collector, Spinner, wait_for

PACKAGE = Path(__file__).resolve().parents[2] / 'dharma_utils'
COMPAT = PACKAGE / 'ros' / 'compat.py'
# Every private name that compat reads: three of rclpy (_take_subscription, a method of the
# executor it overrides), and _threads of concurrent.futures. Each one has a test below.
INTERNALS = {'_executor', '_parameter_overrides', '_take_subscription', '_threads'}


@pytest.fixture
def ros():
    compat.init()
    yield
    compat.try_shutdown()


def _private_reads(path: Path):
    """Yield (name, line) for the underscore names a file reads or imports and does not define."""
    tree = ast.parse(path.read_text(encoding='utf-8'))
    own = set()
    for node in ast.walk(tree):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
            own.add(node.name)
        elif isinstance(node, ast.Name) and isinstance(node.ctx, ast.Store):
            own.add(node.id)
        elif isinstance(node, ast.Attribute) and isinstance(node.ctx, ast.Store):
            own.update({node.attr} if getattr(node.value, 'id', '') in ('self', 'cls') else ())
    for node in ast.walk(tree):
        names, inherited = [], False
        if isinstance(node, ast.Attribute):
            names = [node.attr]
            # super()._name: the base class's own (rclpy's), whatever the file overrides
            inherited = getattr(getattr(node.value, 'func', None), 'id', '') == 'super'
        elif isinstance(node, ast.Call) and getattr(node.func, 'id', '') in ('getattr', 'hasattr'):
            names = [a.value for a in node.args[1:2] if isinstance(a, ast.Constant)]
        elif isinstance(node, (ast.Import, ast.ImportFrom)):
            names = [part for alias in node.names for part in alias.name.split('.')]
            names += (getattr(node, 'module', None) or '').split('.')
        for name in names:
            private = isinstance(name, str) and name.startswith('_') and not name.startswith('__')
            if private and (inherited or name not in own):
                yield name, node.lineno


def test_private_names_are_read_in_compat_only():
    elsewhere = [
        f'{path.relative_to(PACKAGE.parent)}:{line} reads {name}'
        for path in sorted(PACKAGE.rglob('*.py'))
        if path != COMPAT
        for name, line in _private_reads(path)
    ]
    assert not elsewhere, '\n'.join(elsewhere)
    assert {name for name, _ in _private_reads(COMPAT)} == INTERNALS


def test_parameter_overrides_of_the_constructor_the_command_line_and_a_file(ros, tmp_path):
    params = tmp_path / 'params.yaml'
    params.write_text('given_parameters:\n  ros__parameters:\n    from_file: 2.5\n')
    node = rclpy.create_node(
        'given_parameters',
        cli_args=['--ros-args', '-p', 'from_cli:=text', '--params-file', str(params)],
        parameter_overrides=[Parameter('from_code', value=7)],
    )
    given = compat.parameter_overrides(node)
    assert given == {'from_file': 2.5, 'from_cli': 'text', 'from_code': 7}
    assert not any(node.has_parameter(name) for name in given)  # given is not declared
    node.destroy_node()


class _Log:
    """Stand-in for the node's logger that keeps the warnings."""

    def __init__(self):
        self.warnings = []

    def warning(self, message, **fields):
        self.warnings.append((message, fields))


def test_a_node_warns_about_given_parameters_it_never_declared(ros):
    names = (
        'gain',
        'gian',
        'zeta',
        'qos_overrides./tf.publisher.depth',
        'robot.sensors.lidar.front.topic',  # sensor sections: read by declare_sensors() only
        'robot.sensors.imu.main.topic',
        'robot.limits.typo',
    )
    node = DharmaNode('typo_probe', parameter_overrides=[Parameter(n, value=1.0) for n in names])
    node.declare_parameter('gain', 0.5)
    node.log = _Log()
    node._warn_unknown_params()
    expected = {'names': 'gian,robot.limits.typo,zeta'}
    assert node.log.warnings == [('unknown parameters ignored (typo?)', expected)]
    node.destroy_node()


def test_wrap_publish_puts_the_wrapper_in_front_of_publish(ros):
    node = rclpy.create_node('wrap_publish')
    seen = []

    def wrap(publish):
        def wrapped(msg):
            seen.append(msg.data)
            if msg.data != 'dropped':
                publish(msg)

        return wrapped

    publisher = node.create_publisher(String, 'compat/wrapped', 10)
    assert compat.wrap_publish(publisher, wrap) is publisher
    collector = Collector(node, String, 'compat/wrapped')
    executor = compat.make_executor(1)
    executor.add_node(node)
    spinner = Spinner(executor)
    assert wait_for(lambda: publisher.get_subscription_count() == 1, 5.0)
    publisher.publish(String(data='dropped'))
    publisher.publish(String(data='kept'))
    assert collector.wait(1, 5.0)
    assert seen == ['dropped', 'kept']
    assert [msg.data for msg in collector.messages] == ['kept']
    spinner.stop()
    node.destroy_node()


def test_the_thread_pool_of_a_multi_threaded_executor_is_found(ros):
    assert isinstance(compat._thread_pool(compat.make_executor(3)), ThreadPoolExecutor)
    assert compat._thread_pool(compat.make_executor(1)) is None


def test_the_worker_threads_of_a_thread_pool_are_found():
    pool = ThreadPoolExecutor(2)
    pool.submit(lambda: None).result()
    workers = compat._workers(pool)
    pool.shutdown()
    assert workers and all(isinstance(worker, threading.Thread) for worker in workers)


def take_as_foxy_and_humble(monkeypatch):
    """Make rclpy take a destroyed subscription as Foxy and Humble do: raise InvalidHandle."""
    take = Executor._take_subscription

    def take_or_raise(self, sub):
        with sub.handle:  # InvalidHandle once the subscription is destroyed
            pass
        return take(self, sub)

    monkeypatch.setattr(Executor, '_take_subscription', take_or_raise)


def ready_handler(executor, subscription, timeout: float = 5.0):
    """Run the ready callbacks here until subscription's turn; return its handler, not run."""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        try:
            handler, entity, _ = executor.wait_for_ready_callbacks(timeout_sec=0.1)
        except TimeoutException:
            continue
        if entity is subscription:
            return handler
        handler()
    raise AssertionError('no message for the subscription')


def test_messages_are_taken_through_take_subscription(ros):
    """compat.MultiThreadedExecutor overrides Executor._take_subscription: rclpy calls it."""
    taken = []

    class Probe(compat.MultiThreadedExecutor):
        def _take_subscription(self, sub):
            taken.append(sub)
            return super()._take_subscription(sub)

    node = rclpy.create_node('take_probe')
    collector = Collector(node, String, 'compat/taken')
    publisher = node.create_publisher(String, 'compat/taken', 10)
    executor = Probe(num_threads=2)
    executor.add_node(node)
    spinner = Spinner(executor)
    try:
        assert wait_for(lambda: publisher.get_subscription_count() == 1, 5.0)
        publisher.publish(String(data='taken'))
        assert collector.wait(1, 5.0)
        assert collector.subscription in taken
    finally:
        spinner.stop()
        node.destroy_node()


@pytest.mark.parametrize(
    'kind', [compat.MultiThreadedExecutor, MultiThreadedExecutor], ids=['compat', 'rclpy']
)
def test_a_subscription_destroyed_after_the_wait(ros, monkeypatch, kind):
    """Foxy and Humble raise InvalidHandle from its take; compat's executor skips it as Jazzy."""
    take_as_foxy_and_humble(monkeypatch)
    node = rclpy.create_node('destroyed_after_the_wait')
    group, got = MutuallyExclusiveCallbackGroup(), []
    events = compat.no_event_handlers()
    sub = node.create_subscription(
        String, 'compat/destroyed', got.append, 10, callback_group=group, event_callbacks=events
    )
    other = node.create_timer(60.0, lambda: None, callback_group=group)
    publisher = node.create_publisher(String, 'compat/destroyed', 10)
    executor = kind(num_threads=2)
    executor.add_node(node)
    try:
        assert wait_for(lambda: publisher.get_subscription_count() == 1, 5.0)
        publisher.publish(String(data='lost'))
        handler = ready_handler(executor, sub)
        assert node.destroy_subscription(sub)  # by another thread, between the wait and the take
        handler()  # what a worker thread does with it
        assert handler.done() and not got
        if kind is compat.MultiThreadedExecutor:  # no message; the group runs its next callback
            assert handler.exception() is None and group.can_execute(other)
        else:  # the error leaves the handler (spin raises it) and the group stays busy
            assert isinstance(handler.exception(), compat.InvalidHandle)
            assert not group.can_execute(other)
    finally:
        compat.stop_executor(executor, 1.0)
        node.destroy_node()
