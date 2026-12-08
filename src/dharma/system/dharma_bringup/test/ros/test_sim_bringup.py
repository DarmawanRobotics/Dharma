"""The whole stack on the simulator: sim.launch.py comes up and its outputs flow end to end."""

# One launch of dharma_bringup's sim.launch.py on robots/example, headless, shared by the tests
# below (in file order).
# Each test waits for its condition with a bounded deadline; none sleeps a fixed time. The launch
# runs in its own session (killed as a group in the teardown) with HOME, the ROS logs and the
# sites in a temporary directory, on the ROS_DOMAIN_ID the caller gives.
# The last tests check the health wait itself on a scripted probe, without the launch.

from __future__ import annotations

import itertools
import math
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import time
from types import SimpleNamespace

from example import example
import pytest

STARTUP_SEC = 40.0  # the whole stack up and every output seen (about 5 s on a desktop)
STOP_SEC = 20.0  # SIGINT to the launch, then SIGKILL
# The stack's own topics (relative: stack_ns is empty in this launch)
HEALTH = 'health/status'
LOCALIZATION = 'localization/status'
SECTOR_SCAN = 'perception/sector_scan'
STARTED = re.compile(r'\[INFO\] \[([\w.-]+)-\d+\]: process started')
ENDED = re.compile(r'\[([\w.-]+)-\d+\]: process (has died|has finished)')

rclpy = pytest.importorskip('rclpy')


def installed(package: str) -> Path:
    """Return the share directory of an installed package; skip the module when it is absent."""
    from ament_index_python.packages import get_package_share_directory

    try:
        return Path(get_package_share_directory(package))
    except LookupError:
        pytest.skip(f'{package} is not installed: the simulator bringup needs the built stack')


def interfaces() -> dict:
    """Return the topics and frames this launch uses, read from the robot and stack files."""
    from dharma_bringup import bringup, driver, stack
    from dharma_bringup import launch as product_launch

    sim_share = installed(stack.SIM[0])
    robot = str(sim_share / 'config' / 'robot.yaml')  # sim.launch.py without robot_params:=
    installed('dharma_bringup')
    files = [
        str(example() / 'stack.yaml'),
        str(sim_share / 'config' / 'stack.yaml'),
        str(example() / 'sim.yaml'),
    ]
    profile, _ = bringup.robot_description(robot)
    _, wired = driver.topics('', profile.driver)
    lio, _, _ = product_launch.sim_outputs(robot, bringup.merge_files(files))
    # every node that always runs on the simulator (docking follows the folder's bringup.yaml)
    always = stack.Options(odometry='external', fiducials=False, docking=False)
    return {
        'cmd_vel': wired.cmd_vel_topic,
        'driver_odom': wired.odom_topic,
        'lio_odom': lio if lio.startswith('/') else f'/{lio}',
        'frames': profile.frames,
        'nodes': set(stack.node_names(always, sim=True)),
    }


class Probe:
    """A node that records what the stack publishes."""

    def __init__(self, topics: dict):
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from tf2_ros import TransformListener

        from dharma_interfaces.msg import HealthStatus, LocalizationStatus, SectorScan
        from dharma_utils.ros import COMMAND, LATCHED, SENSOR, compat

        self.node = rclpy.create_node('sim_bringup_probe')
        self.buffer = compat.tf_buffer(node=self.node)
        self.listener = TransformListener(self.buffer, self.node)
        self.last: dict[str, object] = {}
        self.levels: list[int] = []
        subscribe = self.node.create_subscription
        for key, kind, qos in (
            ('driver_odom', Odometry, SENSOR),
            ('lio_odom', Odometry, SENSOR),
            ('cmd_vel', Twist, COMMAND),
        ):
            subscribe(kind, topics[key], self.keep(key), qos)
        subscribe(HealthStatus, HEALTH, self.on_health, LATCHED)
        subscribe(LocalizationStatus, LOCALIZATION, self.keep('localization'), LATCHED)
        subscribe(SectorScan, SECTOR_SCAN, self.keep('scan'), SENSOR)

    def keep(self, key: str):
        """Return a callback that keeps the newest message under key."""
        return lambda msg: self.last.__setitem__(key, msg)

    def on_health(self, msg) -> None:
        self.levels.append(msg.level)
        self.last['health'] = msg

    def spin_once(self) -> None:
        """Handle the next message, waiting up to 0.1 s for one."""
        rclpy.spin_once(self.node, timeout_sec=0.1)

    def running(self) -> set[str]:
        """Return the full names of the nodes in the graph."""
        names = self.node.get_node_names_and_namespaces()
        return {f'{ns.rstrip("/")}/{name}' for name, ns in names}

    def close(self) -> None:
        self.node.destroy_node()


class Stack:
    """The running launch, its log and the probe."""

    def __init__(self, process: subprocess.Popen, log: Path, probe: Probe, topics: dict):
        self.process, self.log, self.probe, self.topics = process, log, probe, topics

    def tail(self, lines: int = 40) -> str:
        text = self.log.read_text(errors='replace').splitlines()
        return '\n'.join(text[-lines:])

    def ended(self) -> list[str]:
        """Return the launch log lines of nodes that exited."""
        return [m.group(0) for m in ENDED.finditer(self.log.read_text(errors='replace'))]

    def seen(self) -> str:
        """Return the topics the probe has seen, for a failure message."""
        return f'seen {sorted(self.probe.last)}'

    def wait(self, what: str, condition, lacking=None) -> None:
        """Spin the probe until condition() holds; fail on a dead launch or the deadline."""
        deadline = time.monotonic() + STARTUP_SEC
        while not condition():
            assert self.process.poll() is None, (
                f'the launch exited ({self.process.returncode}) waiting for {what}:\n{self.tail()}'
            )
            dead = self.ended()
            assert not dead, f'a node exited waiting for {what}: {dead}\n{self.tail()}'
            assert time.monotonic() < deadline, (
                f'no {what} within {STARTUP_SEC:.0f} s; {(lacking or self.seen)()}; '
                f'log {self.log}:\n{self.tail()}'
            )
            self.probe.spin_once()

    def wait_nodes(self, what: str, names: set[str]) -> None:
        """Spin the probe until every node of names is in the graph; fail with the missing ones."""
        self.wait(
            what,
            lambda: names <= self.probe.running(),
            lambda: f'not in the graph: {sorted(names - self.probe.running())}',
        )

    def wait_health(self) -> None:
        """Spin the probe until a health status received from now on is not ERROR."""
        from dharma_interfaces.msg import HealthStatus

        probe, count = self.probe, len(self.probe.levels)

        def settled() -> bool:  # a status from before the wait (a start-up WARN) does not count
            return len(probe.levels) > count and probe.levels[-1] != HealthStatus.ERROR

        def last() -> str:
            if len(probe.levels) == count:
                return f'no {HEALTH} since the wait began'
            return f'health ERROR: {list(probe.last["health"].issues)}'

        self.wait(f'{HEALTH} without ERROR', settled, last)


@pytest.fixture(scope='module')
def sim_stack(tmp_path_factory):
    """Start sim.launch.py headless in a temporary home; yield the Stack; stop the launch."""
    if shutil.which('ros2') is None:
        pytest.skip('ros2 CLI not available')
    topics = interfaces()
    root = tmp_path_factory.mktemp('sim_bringup')
    log = root / 'launch.log'
    env = {**os.environ, 'HOME': str(root), 'ROS_LOG_DIR': str(root / 'ros_log')}
    command = [
        'ros2', 'launch', 'dharma_bringup', 'sim.launch.py', f'config:={example()}',
        'rviz:=false', f'sites_dir:={root}',
    ]  # fmt: skip
    with open(log, 'w') as out:
        process = subprocess.Popen(
            command, stdout=out, stderr=subprocess.STDOUT, env=env, start_new_session=True
        )
    from dharma_utils.ros import compat

    compat.init()
    probe = Probe(topics)
    try:
        yield Stack(process, log, probe, topics)
    finally:
        probe.close()
        compat.try_shutdown()
        stop(process)


def stop(process: subprocess.Popen) -> None:
    """SIGINT the launch and its nodes (one process group), SIGKILL them when they hang."""
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=STOP_SEC)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        process.wait()


def test_every_node_of_the_stack_runs(sim_stack):
    sim_stack.wait_nodes('every node in the graph', sim_stack.topics['nodes'])


def test_the_odometry_reaches_the_stack(sim_stack):
    # the driver's odometry and the estimator's (dharma_sim stands in for FAST-LIO)
    last = sim_stack.probe.last
    sim_stack.wait('odometry', lambda: {'driver_odom', 'lio_odom'} <= set(last))


def test_localization_publishes_map_odom_base(sim_stack):
    from rclpy.time import Time

    from dharma_interfaces.msg import LocalizationStatus

    probe, frames = sim_stack.probe, sim_stack.topics['frames']

    def localized() -> bool:
        status = probe.last.get('localization')
        return status is not None and status.state != LocalizationStatus.NONE

    def chain() -> bool:
        pairs = ((frames.map, frames.odom), (frames.odom, frames.base))
        return all(probe.buffer.can_transform(a, b, Time()) for a, b in pairs)

    sim_stack.wait(f'{LOCALIZATION} past NONE', localized)
    sim_stack.wait(f'TF {frames.map} -> {frames.odom} -> {frames.base}', chain)


def test_perception_sees_the_simulated_lidar(sim_stack):
    from dharma_interfaces.msg import SectorScan

    def seen() -> bool:  # one sector with a real range: the cloud and its mount TF arrived
        scan = sim_stack.probe.last.get('scan')
        ranges = list(scan.ranges) if scan is not None else []
        return any(math.isfinite(r) and r > SectorScan.BLOCKED for r in ranges)

    sim_stack.wait(f'{SECTOR_SCAN} with a range', seen)


def test_health_reports_no_error(sim_stack):
    # the stack is up (the tests above), but the node that came up last may reach the mux and
    # health only now (perception on a busy computer: "protective field: no fresh safety scan"):
    # wait for a status from now on without ERROR, never a single look at the next one
    sim_stack.wait_health()


def test_the_mux_publishes_on_the_driver_cmd_vel(sim_stack):
    """control_mux_node is the one publisher of the driver's cmd_vel, and the sim drives on it."""
    probe, topic = sim_stack.probe, sim_stack.topics['cmd_vel']

    def wired() -> bool:  # the graph, not a message: an idle mux publishes nothing
        writers = probe.node.get_publishers_info_by_topic(topic)
        readers = probe.node.get_subscriptions_info_by_topic(topic)
        return [w.node_name for w in writers] == ['control_mux_node'] and any(
            r.node_name == 'sim_robot_node' for r in readers
        )

    sim_stack.wait(f'control_mux_node -> {topic} -> sim_robot_node', wired)


def test_no_node_exited(sim_stack):
    started = {f'/{n}' for n in STARTED.findall(sim_stack.log.read_text(errors='replace'))}
    assert started, f'the launch started no node:\n{sim_stack.tail()}'
    assert sim_stack.ended() == [], sim_stack.tail()
    assert sim_stack.process.poll() is None, sim_stack.tail()
    # a node outside the always-running set (docking_node) may join the graph only now on a busy
    # computer: wait for it as for the others, never a single look at the graph
    sim_stack.wait_nodes('every started node in the graph', started)


# The health wait on a scripted probe: no launch, no ROS graph.


class ScriptedProbe(Probe):
    """A probe without a node: each spin receives the next health status of a script."""

    def __init__(self, statuses):
        self.last, self.levels, self.script = {}, [], iter(statuses)

    def spin_once(self) -> None:
        status = next(self.script, None)
        if status is not None:
            self.on_health(status)


def scripted(tmp_path: Path, statuses) -> Stack:
    """Return the Stack of a launch that runs (its log empty) with a scripted probe."""
    log = tmp_path / 'launch.log'
    log.touch()
    return Stack(SimpleNamespace(poll=lambda: None), log, ScriptedProbe(statuses), {})


def health(level: str, *issues: str):
    """Return a HealthStatus of a level name (OK, WARN, ERROR) with issues."""
    from dharma_interfaces.msg import HealthStatus

    return HealthStatus(level=getattr(HealthStatus, level), issues=list(issues))


def test_the_health_wait_outlasts_a_start_up_error(tmp_path):
    # perception came up last: its first safety scans had not reached the mux and health yet
    script = [
        health('ERROR', 'protective field: no fresh safety scan'),
        health('ERROR', 'protective field: safety scan blind'),
        health('WARN', '/docking_node not running yet (start-up)'),
    ]
    stack = scripted(tmp_path, script)
    stack.wait_health()
    assert len(stack.probe.levels) == 3


def test_the_health_wait_names_an_error_that_stays(tmp_path, monkeypatch):
    monkeypatch.setitem(globals(), 'STARTUP_SEC', 0.2)
    blind = health('ERROR', 'protective field: safety scan blind')
    before = health('WARN', 'no control/status received')
    stack = scripted(tmp_path, itertools.chain([before], itertools.repeat(blind)))
    stack.probe.spin_once()  # a status received before the wait: it does not count
    with pytest.raises(AssertionError, match=re.escape(f'health ERROR: {list(blind.issues)}')):
        stack.wait_health()
