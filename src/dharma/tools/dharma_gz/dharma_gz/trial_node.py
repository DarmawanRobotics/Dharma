"""Run one trial in Gazebo: load a route, AUTO, start; report how it went (stdout, JSON)."""

from __future__ import annotations

import argparse
from collections import Counter
import contextlib
import json
import math
import re
import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from dharma_interfaces.msg import NavigationStatus
from dharma_interfaces.srv import LoadPath, SetMode

STATES = {0: 'INACTIVE', 1: 'JOINING', 2: 'FOLLOWING', 3: 'APPROACHING', 4: 'DWELLING',
          5: 'PAUSED', 6: 'BLOCKED', 7: 'OFF_PATH', 8: 'GOAL_REACHED', 9: 'FAILED'}  # fmt: skip


class TrialNode(Node):
    """Drive one route and tally the follower's states, the commands and the judge."""

    def __init__(self):
        super().__init__('sim_trial')
        rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.nav, self.judge = None, None
        self.state_time: Counter = Counter()
        self.messages: Counter = Counter()
        self.cmd_speeds: list[float] = []
        self.stops = 0
        self.reverse_s = 0.0
        self._moving = False
        self.create_subscription(NavigationStatus, '/navigation/status', self.on_nav, rel)
        self.create_subscription(String, '/sim/judge', self.on_judge, rel)
        self.create_subscription(Twist, '/s10/cmd_vel', self.on_cmd, 10)
        self.last_cmd_t = None
        self.timeline: list = []
        self.last_key = None

    def on_nav(self, msg: NavigationStatus):
        """Keep the latest navigation status."""
        self.nav = msg

    def on_judge(self, msg: String):
        """Keep the judge's latest tally."""
        self.judge = json.loads(msg.data)

    def on_cmd(self, msg: Twist):
        """Count stops and reversing from the commands to the driver."""
        now = time.monotonic()
        dt = 0.0 if self.last_cmd_t is None else min(now - self.last_cmd_t, 0.2)
        self.last_cmd_t = now
        speed = math.hypot(msg.linear.x, msg.linear.y)
        self.cmd_speeds.append(speed)
        if msg.linear.x < -0.02:
            self.reverse_s += dt
        moving = speed > 0.03 or abs(msg.angular.z) > 0.05
        if self._moving and not moving:
            self.stops += 1
        self._moving = moving

    def call(self, kind, name: str, request, timeout: float = 10.0):
        """Call a service and return its message (RuntimeError: unavailable or refused)."""
        client = self.create_client(kind, name)
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'{name} not available')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        result = future.result()
        if result is None or not result.success:
            raise RuntimeError(f'{name}: {getattr(result, "message", "no answer")}')
        return result.message


def run(route: str, timeout: float) -> dict:
    """Drive the route once and return the report."""
    node = TrialNode()
    node.call(LoadPath, '/navigation/load_path', LoadPath.Request(path=route))
    node.call(SetMode, '/control/set_mode', SetMode.Request(mode='auto', source=''))
    started = node.call(Trigger, '/navigation/start', Trigger.Request())
    t0, last = time.monotonic(), time.monotonic()
    while time.monotonic() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.1)
        now = time.monotonic()
        if node.nav is not None:
            node.state_time[STATES.get(node.nav.state, str(node.nav.state))] += now - last
            if node.nav.message:
                node.messages[node.nav.message.split(':')[0][:60]] += now - last
            key = (node.nav.state, re.sub(r'[-+]?[0-9.]+', '#', node.nav.message)[:60])
            if key != node.last_key:  # a timeline of the follower's states and messages
                node.last_key = key
                node.timeline.append(
                    [
                        round(now - t0, 1),
                        STATES.get(node.nav.state, '?'),
                        round(node.nav.remaining, 1),
                        node.nav.message[:150],
                    ]
                )
            if node.nav.state in (8, 9):
                break
        last = now
    nav = node.nav
    result = {
        'route': route,
        'start': started,
        'seconds': round(time.monotonic() - t0, 1),
        'final': STATES.get(nav.state, '?') if nav else None,
        'remaining_m': round(nav.remaining, 2) if nav else None,
        'states_s': {k: round(v, 1) for k, v in node.state_time.most_common()},
        'messages_s': {k: round(v, 1) for k, v in node.messages.most_common(8)},
        'stops': node.stops,
        'reverse_s': round(node.reverse_s, 1),
        'mean_cmd_speed': round(sum(node.cmd_speeds) / max(len(node.cmd_speeds), 1), 3),
        'judge': node.judge,
        'timeline': node.timeline[-400:],
    }
    with contextlib.suppress(RuntimeError):
        node.call(Trigger, '/navigation/stop', Trigger.Request(), 3.0)
    node.destroy_node()
    return result


def main():
    """Run one trial from the command line."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('route', nargs='?', default='mall/routes/aisle.csv')
    parser.add_argument('--timeout', type=float, default=180.0)
    args = parser.parse_args()
    rclpy.init()
    try:
        print(json.dumps(run(args.route, args.timeout), indent=1))
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
