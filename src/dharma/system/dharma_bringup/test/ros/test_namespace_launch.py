"""The simulator bringup under stack_ns: every node runs there and reads its parameter files."""

from __future__ import annotations

from importlib import metadata
import os
import signal
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
import pytest
from rcl_interfaces.msg import Parameter as ParameterMsg
from rcl_interfaces.srv import GetParameters, ListParameters
import rclpy
from rclpy.parameter import Parameter
from stub_product import PRODUCT, PRODUCT_ROOT

from dharma_bringup import bringup, driver, launch, stack, testing
from dharma_utils.ros import compat

NS = 'ns_test/r1'
STARTUP_SEC = 60.0
# What sim() merges over the package defaults: dharma_sim's config/stack.yaml, the estimator
# names it derives from the simulator's outputs (launch.sim_estimator), then these.
PRODUCT_FILES = ('stack.yaml', 'sim.yaml')
# Written by the bringup itself (the started nodes, the driver's battery): checked apart.
DERIVED = {(stack.HEALTH_NODE, 'nodes.expected'), (stack.HEALTH_NODE, 'sensors.topics')}
# The stub product's sim() under stack_ns, with the installed stack packages.
LAUNCH = f"""
from pathlib import Path

from dharma_bringup import launch, launch_utils

installed = launch_utils.share


def share(package, *path):
    if package == {PRODUCT!r}:
        return str(Path({str(PRODUCT_ROOT)!r}).joinpath(*path))
    return installed(package, *path)


launch_utils.share = share


def generate_launch_description():
    return launch.sim({PRODUCT!r})
"""


def entry_points() -> list:
    """Return the dharma.console entry points of the installed stack."""
    found = metadata.entry_points()
    if hasattr(found, 'select'):
        return list(found.select(group='dharma.console'))
    return list(found.get('dharma.console', []))  # Python 3.8 (Foxy)


def configured(arguments: dict[str, dict]) -> dict[str, dict]:
    """Return node -> {parameter: value}: package files, the product's, launch arguments."""
    simulated = os.path.join(get_package_share_directory(stack.SIM[0]), 'config', 'stack.yaml')
    merged = [simulated, *(str(PRODUCT_ROOT / 'config' / f) for f in PRODUCT_FILES)]
    product = [bringup.load_params(f) for f in merged]
    robot = os.path.join(get_package_share_directory(stack.SIM[0]), 'config', 'robot.yaml')
    estimator = launch.sim_estimator(robot, bringup.merge_files(merged))
    product.insert(1, {f'/**/{node}': section for node, section in estimator.items()})
    out = {}
    for ep in entry_points():
        info = ep.load()()
        share = get_package_share_directory(info['package'])
        files = [bringup.load_params(os.path.join(share, f)) for f in info['defaults']]
        for node, table in testing.package_defaults(info, files + product).items():
            values = {k: e.default for k, e in table.items() if (node, k) not in DERIVED}
            given = arguments.get(node, {})
            out[node] = {**values, **{k: v for k, v in given.items() if k in values}}
    return out


@pytest.fixture(scope='module')
def stack_under_ns(tmp_path_factory):
    """Start the simulator bringup under NS; yield a probe node; stop the launch."""
    root = tmp_path_factory.mktemp('ns_launch')
    launch_file = root / 'sim.launch.py'
    launch_file.write_text(LAUNCH)
    command = ['ros2', 'launch', str(launch_file), f'stack_ns:={NS}', f'sites_dir:={root}']
    with open(root / 'launch.log', 'w') as log:
        process = subprocess.Popen(
            command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True
        )
    compat.init()
    probe = rclpy.create_node('namespace_probe')
    try:
        yield probe, process, root
    finally:
        probe.destroy_node()
        compat.try_shutdown()
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=20)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


def running(probe) -> set[str]:
    """Return the full names of the nodes the probe sees."""
    names = probe.get_node_names_and_namespaces()
    return {f'{ns.rstrip("/")}/{name}' for name, ns in names}


def options(**values) -> stack.Options:
    """Return the Options of sim() under NS with its defaults."""
    return stack.Options(stack_ns=NS, odometry='external', fiducials=False, **values)


def expected() -> set[str]:
    """Return the nodes sim() starts under NS."""
    return set(stack.node_names(options(), sim=True))


def launch_arguments(sites_dir: str) -> dict:
    """Return node -> the arguments sim() gives its package launch (dharma_sim's robot file)."""
    robot = os.path.join(get_package_share_directory(stack.SIM[0]), 'config', 'robot.yaml')
    profile, _ = bringup.robot_description(robot)
    robot_ns, wired = driver.topics('', profile.driver)
    o = options(sites_dir=sites_dir, site='mall_loop', robot_ns=robot_ns)  # sim()'s defaults
    includes = [stack.sim_include(o), *stack.compose(o, wired)]
    by_package = {i.package: i.arguments for i in includes}
    components = [*stack.COMPONENTS.values(), stack.SIM]
    return {n: by_package.get(package, {}) for package, _, nodes in components for n in nodes}


def wait_for(probe, names: set[str], process) -> set[str]:
    """Return the nodes seen once every name runs or the startup time is over."""
    deadline = time.monotonic() + STARTUP_SEC
    seen = set()
    while time.monotonic() < deadline and process.poll() is None:
        rclpy.spin_once(probe, timeout_sec=0.5)
        seen = running(probe)
        if names <= seen:
            break
    return seen


def call(probe, node: str, service: str, kind, request):
    """Return the response of one parameter service of a running node."""
    client = probe.create_client(kind, f'{node}/{service}')
    try:
        assert client.wait_for_service(timeout_sec=10.0), f'{node}/{service}'
        future = client.call_async(request)
        rclpy.spin_until_future_complete(probe, future, timeout_sec=10.0)
        assert future.done(), f'{node}/{service}: no answer'
        return future.result()
    finally:
        probe.destroy_client(client)


def get(probe, node: str, names: list[str]) -> dict:
    """Return the values of the names a running node declares (the others are left out)."""
    listed = call(probe, node, 'list_parameters', ListParameters, ListParameters.Request())
    names = sorted(set(names) & set(listed.result.names))
    response = call(
        probe, node, 'get_parameters', GetParameters, GetParameters.Request(names=names)
    )
    return {
        n: Parameter.from_parameter_msg(ParameterMsg(name=n, value=v)).value
        for n, v in zip(names, response.values)
    }


def plain(value):
    """Return a parameter value comparable with a coerced default (lists as tuples)."""
    if value is None:  # Foxy leaves an empty list unset: it has no element type
        return ()
    return tuple(value) if isinstance(value, (list, tuple)) or hasattr(value, 'tolist') else value


def test_every_node_runs_under_stack_ns(stack_under_ns):
    probe, process, root = stack_under_ns
    log = root / 'launch.log'
    names = expected()
    seen = wait_for(probe, names, process)
    assert names <= seen, f'missing {sorted(names - seen)}; see {log}'
    roots = {f'/{n.rsplit("/", 1)[1]}' for n in names}
    assert not roots & seen, sorted(roots & seen)


def test_namespaced_nodes_read_their_parameter_files(stack_under_ns):
    probe, process, root = stack_under_ns
    log = root / 'launch.log'
    names = expected()
    wait_for(probe, names, process)
    values = configured(launch_arguments(str(root)))
    checked = {}
    for full in sorted(names):
        wanted = values.get(full.rsplit('/', 1)[1], {})
        if not wanted:
            continue
        got = get(probe, full, sorted(wanted))
        wrong = {
            k: (plain(got[k]), plain(v))
            for k, v in wanted.items()
            if k in got and plain(got[k]) != plain(v)
        }
        assert not wrong, f'{full}: (running, configured) {wrong}; see {log}'
        checked[full.rsplit('/', 1)[1]] = got
    # The product's sim.yaml changes the code default: proof the merged file reached the node.
    assert checked['lidar_sector_node']['input.type'] == 'pointcloud2'
    assert len(checked) >= 10, sorted(checked)


def test_health_expects_the_namespaced_nodes(stack_under_ns):
    probe, process, root = stack_under_ns
    log = root / 'launch.log'
    names = expected()
    wait_for(probe, names, process)
    health = f'/{NS}/{stack.HEALTH_NODE}'
    listed = get(probe, health, ['nodes.expected'])['nodes.expected']
    assert set(listed) == names, f'{sorted(set(listed) ^ names)}; see {log}'


def test_the_simulated_lio_outputs_reach_the_stack(stack_under_ns):
    # The consumers read FAST-LIO's absolute names (mapping, health's sensors.topics)
    probe, process, root = stack_under_ns
    wait_for(probe, expected(), process)
    for topic in ('/Odometry', '/cloud_registered_body'):
        assert probe.count_publishers(topic) >= 1, f'nobody publishes {topic}; see {root}'
        assert probe.count_subscribers(topic) >= 1, f'nobody reads {topic}; see {root}'
        assert probe.count_publishers(f'/{NS}{topic}') == 0, f'/{NS}{topic}'


def test_the_simulated_imu_reaches_the_odometry_monitor(stack_under_ns):
    # dharma_sim's robot file describes no IMU: the simulator publishes on its relative livox/imu
    probe, process, root = stack_under_ns
    wait_for(probe, expected(), process)
    assert probe.count_publishers('/livox/imu') >= 1, f'nobody publishes /livox/imu; see {root}'
    assert probe.count_publishers(f'/{NS}/livox/imu') == 0, f'/{NS}/livox/imu'
    monitor = f'/{NS}/{stack.COMPONENTS["odometry"][2][0]}'
    topic = get(probe, monitor, ['imu_topic'])['imu_topic']
    if topic:  # empty: the monitor has no tilt check, wherever the IMU is
        assert probe.count_publishers(topic) >= 1, f'{monitor} reads {topic}; see {root}'
