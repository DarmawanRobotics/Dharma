"""Check once that the follower guard is at least as cautious as the control mux field."""

from __future__ import annotations

from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters

FIELD_PARAMETERS = ('field.lateral_margin', 'field.human_speed', 'field.margin')
POLL_SEC = 5.0


class ControlFieldCheck:
    """
    Ask the control mux for its field parameters and log every mismatch with the guard.

    Best effort: the mux may start later or run under another name (control_node, '' turns
    the check off); the check repeats every POLL_SEC until the mux answered once.
    """

    def __init__(
        self,
        node,
        control_node: str,
        check,
        problem: str = 'guard less cautious than the control field',
        fine: str = 'guard covers the control field',
    ):
        self.node = node
        self.check = check
        self.problem, self.fine = problem, fine
        self.client = None
        self.pending = None
        self.timer = None
        if control_node:
            name = f'{control_node.rstrip("/")}/get_parameters'
            self.client = node.create_client(GetParameters, name)
            self.timer = node.every(POLL_SEC, self.poll, steady=True)

    def poll(self):
        """Send the request when the mux is there and no request is in flight."""
        if self.pending is not None or not self.client.service_is_ready():
            return
        self.pending = self.client.call_async(GetParameters.Request(names=FIELD_PARAMETERS))
        self.pending.add_done_callback(self.on_answer)

    def on_answer(self, future):
        """Compare the answer with the guard; stop polling once it is in."""
        self.pending = None
        response = future.result()
        if response is None or len(response.values) != len(FIELD_PARAMETERS):
            return
        values = [_number(v) for v in response.values]
        if values[0] is None:
            return
        self.timer.cancel()
        problems = self.check(values[0], values[1] or 0.0, values[2] or 0.0)
        for problem in problems:
            self.node.log.error(self.problem, detail=problem)
        if not problems:
            self.node.log.info(self.fine, lateral_margin=values[0])


def _number(value) -> float | None:
    if value.type == ParameterType.PARAMETER_DOUBLE:
        return float(value.double_value)
    if value.type == ParameterType.PARAMETER_INTEGER:
        return float(value.integer_value)
    return None
