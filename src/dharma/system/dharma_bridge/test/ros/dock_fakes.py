"""docking_node, the charging point service and the map pose, as the bridge sees them."""

from __future__ import annotations

import math

from geometry_msgs.msg import TransformStamped
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

from dharma_interfaces.msg import DockingStatus
from dharma_interfaces.srv import SetChargingPoint
from dharma_utils.ros import LATCHED

DOCK_SERVICES = ('dock', 'undock', 'cancel')


class FakeDocking:
    """docking/status at hz and docking/dock, undock, cancel answering as set in answers."""

    def __init__(self, rig, hz: float = 2.0):
        self.calls: list = []
        self.answers = {name: (True, f'{name} ok') for name in DOCK_SERVICES}
        self.status = DockingStatus()
        self.publishing = True
        h = rig.helper
        with rig.paused():
            self._pub = h.create_publisher(DockingStatus, 'docking/status', LATCHED)
            for name in DOCK_SERVICES:
                h.create_service(Trigger, f'docking/{name}', self._answer(name))
            h.create_timer(1.0 / hz, self.publish)
        self.publish()

    def set(self, state: int, message: str = '', charging: bool = False, charge_state: str = ''):
        self.status = DockingStatus(
            state=state, message=message, charging=charging, charge_state=charge_state
        )
        self.publish()

    def publish(self):
        if self.publishing:
            self._pub.publish(self.status)

    def _answer(self, name: str):
        def answer(_request, response):
            self.calls.append(name)
            response.success, response.message = self.answers[name]
            return response

        return answer


class FakeChargingPoint:
    """site/set_charging_point of the site manager, and map <- base_link on /tf at 20 Hz."""

    def __init__(self, rig, pose=(1.5, -0.25, 0.5)):
        self.pose = pose
        self.requests: list = []
        self.answer = (True, 'charging point of yard set')
        self.publishing = True
        h = self._helper = rig.helper
        with rig.paused():
            h.create_service(SetChargingPoint, 'site/set_charging_point', self._on_set)
            self._tf = h.create_publisher(TFMessage, '/tf', 100)
            h.create_timer(0.05, self.publish)

    def publish(self):
        if not self.publishing:
            return
        x, y, yaw = self.pose
        t = TransformStamped()
        t.header.stamp = self._helper.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = 'map', 'base_link'
        t.transform.translation.x, t.transform.translation.y = float(x), float(y)
        t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self._tf.publish(TFMessage(transforms=[t]))

    def _on_set(self, request, response):
        self.requests.append((request.x, request.y, request.yaw))
        response.success, response.message = self.answer
        return response
