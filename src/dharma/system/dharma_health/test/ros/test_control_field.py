"""A STALE protective field is an error in health that only the mux acts on; BLIND stops."""

from __future__ import annotations

from diagnostic_msgs.msg import DiagnosticStatus
from test_health_node import start_rig, stop_rig

from dharma_health.core.checks.state import Field
from dharma_interfaces.msg import ControlStatus, HealthStatus

STALE = 'protective field: no fresh safety scan'
BLIND = 'protective field: safety scan blind'


def test_a_stale_field_is_an_error_that_keeps_the_speed_and_blind_stops():
    rig = start_rig('health_control_field')

    def settle(control: ControlStatus):
        """Publish healthy inputs and control, then wait until the status shows control."""
        rig.publish_states()
        rig.control.publish(control)
        rig.stream(0.8, age=0.01)
        return rig.status.last

    try:
        status = settle(ControlStatus(field=int(Field.CLEAR)))
        assert status.level == HealthStatus.OK and status.speed_scale == 1.0, status.issues
        for field, line, scale in ((Field.STALE, STALE, 1.0), (Field.BLIND, BLIND, 0.0)):
            status = settle(ControlStatus(field=int(field)))
            assert status.level == HealthStatus.ERROR and list(status.issues) == [line]
            assert status.speed_scale == scale, field  # STALE: the mux holds AUTO by itself
            assert rig.diagnostic('state:control').level == DiagnosticStatus.ERROR
        estop = ControlStatus(estop=True, estop_reasons=['hw button'], field=int(Field.STALE))
        status = settle(estop)
        assert status.level == HealthStatus.ERROR and status.speed_scale == 0.0
        assert status.issues[0] == 'e-stop engaged (hw button)'
        status = settle(ControlStatus(field=int(Field.CLEAR)))
        assert status.level == HealthStatus.OK and status.speed_scale == 1.0, status.issues
    finally:
        stop_rig(rig)
