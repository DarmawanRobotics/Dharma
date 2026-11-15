"""The monitor's listener in-process: latched status, diagnostics, battery and /rosout."""

from __future__ import annotations

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
import rclpy
from sensor_msgs.msg import BatteryState

from dharma_console.core.monitor.panels import build_panels, watches
from dharma_console.core.monitor.text import enum_label
from dharma_console.core.product import Panel, Product
from dharma_console.ros.listener import Listener
from dharma_interfaces.msg import ControlStatus, NavigationStatus
from dharma_utils.ros import LATCHED
from dharma_utils.testing import wait_for


def test_real_message_constants_name_the_enums():
    assert enum_label(ControlStatus(), 'mode', ControlStatus.MODE_REMOTE) == 'REMOTE'
    assert enum_label(ControlStatus(), 'field', ControlStatus.FIELD_LIMITED) == 'LIMITED'
    msg = NavigationStatus(state=NavigationStatus.OFF_PATH)
    assert enum_label(msg, 'state', msg.state) == 'OFF_PATH'


def test_listener_collects_status_battery_diagnostics_and_logs():
    rclpy.init()
    ns = '/console_test'
    product = Product(
        namespace=ns,
        battery_topic='robot/battery',
        panels=(Panel('Nav raw', 'navigation/status', 'dharma_interfaces/msg/NavigationStatus'),),
    )
    helper = rclpy.create_node('console_helper', namespace=ns)
    listener = Listener(watches(product), ns)
    try:
        control = helper.create_publisher(ControlStatus, 'control/status', LATCHED)
        control.publish(ControlStatus(mode=ControlStatus.MODE_REMOTE, remote_source='handheld'))
        battery = helper.create_publisher(BatteryState, 'robot/battery', 10)
        diagnostics = helper.create_publisher(DiagnosticArray, 'diagnostics', 10)
        item = DiagnosticStatus(level=DiagnosticStatus.WARN, name='health: x', message='x late')

        def published() -> bool:
            battery.publish(BatteryState(percentage=0.5, voltage=24.0))
            diagnostics.publish(DiagnosticArray(status=[item]))
            helper.get_logger().warning('console test warning')
            rclpy.spin_once(helper, timeout_sec=0.05)
            got = listener.received()
            logs = [log.text for log in listener.logs()]
            topics = {f'{ns}/robot/battery', 'robot/battery', 'diagnostics', 'control/status'}
            return len(topics & set(got)) >= 3 and 'console test warning' in logs

        assert wait_for(published, 10.0), (list(listener.received()), listener.problems)
        panels = build_panels(product, listener.received(), [], listener.logs(), 0.0)
        texts = {p.title: [line.text for line in p.lines] for p in panels}
        assert texts['Robot'][0] == 'Mode: REMOTE (handheld)'
        assert any(t.startswith('Battery: 50 %') for t in texts['Robot'])
        assert 'x late' in texts['Health']
        assert any('console test warning' in t for t in texts['Warnings'])
        assert listener.system().cores >= 1
    finally:
        listener.close()
        helper.destroy_node()
        rclpy.shutdown()
