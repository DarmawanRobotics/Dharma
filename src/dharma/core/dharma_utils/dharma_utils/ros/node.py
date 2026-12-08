"""DharmaNode: an rclpy Node with typed configuration, structured logging, TF and safe timers."""

from __future__ import annotations

import threading
from typing import TypeVar

from rclpy.node import Node

from dharma_utils.config import ConfigError, entries
from dharma_utils.log import Logger, ros_logger
from dharma_utils.robot import Imu, Lidar, RobotProfile, Sensors, require_measured
from dharma_utils.robot.sensors import IMU_SECTION, LIDAR_SECTION, imu_prefix, lidar_prefix
from dharma_utils.ros import compat
from dharma_utils.ros.params import LiveConfig, ParamBinder
from dharma_utils.ros.qos import LATCHED
from dharma_utils.ros.tf import TfCache, TfPublisher
from dharma_utils.ros.time import steady_clock

T = TypeVar('T')

SENSOR_SECTIONS = (f'robot.{LIDAR_SECTION}', f'robot.{IMU_SECTION}')
"""robot.sensors.lidar. and robot.sensors.imu.: declared by declare_sensors() only."""


class DharmaNode(Node):
    """Base class of every Dharma node."""

    _destroyed = False  # class level: rclpy creates publishers inside Node.__init__
    TF_DYNAMIC = True
    """False: self.tf listens to /tf_static only, for a node that needs no moving frame."""

    def __init__(self, name: str, **kwargs):
        super().__init__(name, **kwargs)
        self.log: Logger = ros_logger(self.get_name(), self.get_logger())
        self._binder = ParamBinder(self)
        self._tf_cache: TfCache | None = None
        self._tf_lock = threading.Lock()  # tf and release_tf from any thread
        self._tf_publisher: TfPublisher | None = None
        self._robot: LiveConfig[RobotProfile] | None = None
        self._sensors: Sensors | None = None
        self._shutdown_hooks: list = []
        self._param_check = self.create_timer(0.5, self._warn_unknown_params)

    def declare_config(self, cls: type[T], prefix: str = '') -> LiveConfig[T]:
        """Declare a configuration dataclass as parameters and return its live value."""
        return self._binder.declare(cls, prefix)

    def declare_robot(self, measured: bool = False) -> LiveConfig[RobotProfile]:
        """Declare robot.* once; measured: raise ConfigError for unset body or limit fields."""
        if self._robot is None:
            names = {e.name for e in entries(RobotProfile, 'robot.')}
            given = [n[len('robot.') :] for n in compat.parameter_overrides(self) if n in names]
            self._robot = self._binder.declare(
                RobotProfile, 'robot.', lambda profile: profile.with_given(given)
            )
        missing = require_measured(self._robot.value) if measured else []
        if missing:
            raise ConfigError(
                [f'{n}: not set; a node that moves the robot needs it measured' for n in missing]
            )
        return self._robot

    def declare_sensors(self) -> Sensors:
        """Declare the section of every listed sensor (once); raise ConfigError on a bad one."""
        if self._sensors is not None:
            return self._sensors
        names = self.declare_robot().value.sensors
        problems, lidars, imus = [], [], []
        for cls, listed, prefix, out in (
            (Lidar, names.lidars, lidar_prefix, lidars),
            (Imu, names.imus, imu_prefix, imus),
        ):
            for name in listed:
                try:
                    out.append((name, self.declare_config(cls, prefix(name)).value))
                except ConfigError as error:
                    problems += error.problems
        given = compat.parameter_overrides(self)
        problems += [
            f'{n}: not a field of a listed sensor (robot.sensors.lidars, robot.sensors.imus)'
            for n in sorted(given)
            if n.startswith(SENSOR_SECTIONS) and not self.has_parameter(n)
        ]
        if problems:
            raise ConfigError(problems)
        self._sensors = Sensors(tuple(lidars), tuple(imus))
        return self._sensors

    @property
    def tf(self) -> TfCache:
        """TF lookups (listener created on first use and after release_tf; /tf: TF_DYNAMIC)."""
        with self._tf_lock:
            if self._tf_cache is None:
                self._tf_cache = TfCache(self, dynamic=self.TF_DYNAMIC)
            return self._tf_cache

    def release_tf(self):
        """Destroy the TF listener (/tf and /tf_static readers); the next tf builds a new one."""
        # A lookup on another thread keeps its cache and finishes on it; the buffer is dropped.
        with self._tf_lock:
            cache, self._tf_cache = self._tf_cache, None
            if cache is not None:
                cache.listener.unregister()

    @property
    def tf_out(self) -> TfPublisher:
        """TF broadcasting (created on first use)."""
        if self._tf_publisher is None:
            self._tf_publisher = TfPublisher(self)
        return self._tf_publisher

    def now_sec(self) -> float:
        """Return the node clock in seconds (simulated time with use_sim_time)."""
        return self.get_clock().now().nanoseconds * 1e-9

    @property
    def destroyed(self) -> bool:
        """True once destroy_node() started: publications are dropped, timers do nothing."""
        return self._destroyed

    def create_publisher(self, *args, **kwargs):
        """Create a publisher without QoS event handlers, publishing nothing once destroyed."""
        # Two default handlers per publisher (Humble+) are waitables every executor wake-up walks;
        # rclpy's Node.__init__ (/parameter_events) and tf2_ros broadcasters come through here too.
        if kwargs.get('event_callbacks') is None:
            kwargs['event_callbacks'] = compat.no_publisher_event_handlers()
        publisher = super().create_publisher(*args, **kwargs)
        return compat.wrap_publish(publisher, self._guarded_publish)

    def create_subscription(self, *args, **kwargs):
        """Create a subscription without QoS event handlers unless event_callbacks is given."""
        # On Jazzy any event handler makes a MultiThreadedExecutor busy-wake once a publisher is
        # matched; the other callbacks of the process then run at a fraction of their rate.
        if kwargs.get('event_callbacks') is None:
            kwargs['event_callbacks'] = compat.no_event_handlers()
        return super().create_subscription(*args, **kwargs)

    def _guarded_publish(self, publish):
        def guarded(msg):
            if self._destroyed:
                return
            try:
                publish(msg)
            except Exception:
                # destroyed or shut down by another thread while publishing: drop it
                if self._destroyed or not self.context.ok():
                    return
                raise

        return guarded

    def destroy_node(self):
        """Destroy the node; later publications from other threads are dropped."""
        self._destroyed = True
        return super().destroy_node()

    def latched(self, msg_type, topic: str):
        """Create a publisher whose last message reaches late subscribers."""
        return self.create_publisher(msg_type, topic, LATCHED)

    def every(self, period: float, callback, *, group=None, steady: bool = False, on_error=None):
        """Create a timer whose exceptions are logged (or passed to on_error), never fatal."""

        def guarded():
            if self._destroyed:
                return
            try:
                callback()
            except Exception as error:
                if on_error is not None:
                    on_error(error)
                else:
                    self.log.exception(f'{callback.__name__} failed', throttle=5.0)

        clock = steady_clock() if steady else None
        return compat.create_timer(self, period, guarded, group=group, clock=clock)

    def add_shutdown_hook(self, hook):
        """Run hook() when the node stops (e.g. publish a zero command)."""
        self._shutdown_hooks.append(hook)

    def run_shutdown_hooks(self):
        """Run every shutdown hook (once, before destroy_node), ignoring their failures."""
        hooks, self._shutdown_hooks = self._shutdown_hooks, []
        if self._destroyed:
            return
        for hook in hooks:
            try:
                hook()
            except Exception:
                self.log.exception('shutdown hook failed')

    def _warn_unknown_params(self):
        self._param_check.cancel()
        given = compat.parameter_overrides(self)
        skipped = ('qos_', *SENSOR_SECTIONS)  # sensor sections: nodes without declare_sensors()
        unknown = sorted(n for n in given if not (self.has_parameter(n) or n.startswith(skipped)))
        if unknown:
            self.log.warning('unknown parameters ignored (typo?)', names=','.join(unknown))
