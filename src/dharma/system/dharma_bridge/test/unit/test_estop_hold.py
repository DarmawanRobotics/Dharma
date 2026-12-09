"""The STOP hold through the commands: estop and the driver's emergency_stop set it."""

from __future__ import annotations

from types import SimpleNamespace

from dharma_bridge.core.commands import Command, Ledger
from dharma_bridge.core.drive import ZERO, Control, Drive
from dharma_bridge.core.elements import decode_json
from dharma_bridge.core.estop import EstopJob
from dharma_bridge.core.types import Cause
from dharma_bridge.utils.commands import Commands

STICK = (0.5, 0.0, 0.25)


class Out:
    """A publisher, and the link: what went out, in order."""

    def __init__(self):
        self.sent: list = []

    def publish(self, msg):
        self.sent.append(msg)

    def send(self, asdu) -> bool:
        self.sent.append(asdu)
        return True


class Log:
    def __init__(self):
        self.lines: list = []

    def error(self, message: str, **_):
        self.lines.append(message)

    warning = info = error


class Patrols:
    """The dock patrols as the e-stop sees them: how often a STOP ended one."""

    def __init__(self):
        self.stops = 0

    def on_estop(self):
        self.stops += 1


def status(now: float = 0.0, estop: bool = False) -> Control:
    return Control('remote', 'handheld', estop, True, now)


def commands(fresh: bool = True) -> Commands:
    """Return the e-stop handlers of Commands around a Drive (fresh: a remote status at 0 s)."""
    made = Commands.__new__(Commands)
    made._drive = Drive('handheld', (1.0, 0.5, 1.5))
    if fresh:
        made._drive.on_status(status())
    made.source, made.ledger, made._jobs = 'handheld', Ledger(), []
    made._cmd_pub, made._estop_pub, made._link = Out(), Out(), Out()
    made._node = SimpleNamespace(log=Log())
    made.patrol = Patrols()
    made._inputs = SimpleNamespace(
        control=SimpleNamespace(estop=False, estop_reasons=[]), charge='idle'
    )
    return made


def test_estop_sets_the_hold_before_anything_goes_out():
    c = commands()
    c._estop(Command(7, 'estop', {}), 0.1)
    assert c._drive.estop_pending
    (zero,) = c._cmd_pub.sent
    assert (zero.linear.x, zero.linear.y, zero.angular.z) == (0.0, 0.0, 0.0)
    assert [m.data for m in c._estop_pub.sent] == ['handheld']
    (running,) = c._link.sent
    assert running.cause == Cause.ACTIVATION_CON and decode_json(running.element)['id'] == 7
    assert c._drive.on_joystick(STICK, 1, 0.2, live=True) == ZERO
    assert c.patrol.stops == 1  # a dock patrol ends with nothing after it


def test_estop_without_a_status_holds_too():
    c = commands(fresh=False)
    c._estop(Command(7, 'estop', {}), 0.1)
    assert c._drive.estop_pending


def test_estop_during_the_robots_charge_task_holds_too():
    c = commands()
    c._inputs.charge = 'undocking'
    c._drive.on_charge('undocking')
    stops = []
    c.robot = SimpleNamespace(emergency_stop=lambda cid, now: stops.append(cid))
    c._estop(Command(7, 'estop', {}), 0.1)
    assert c._drive.estop_pending and stops == [7]  # the driver's emergency_stop answers
    assert c._drive.on_joystick(STICK, 1, 0.2, live=True) is None  # the charge task drops it
    c._drive.on_charge('idle')
    assert c._drive.on_joystick(STICK, 2, 0.3, live=True) == ZERO, 'held after the task'


def test_estop_alongside_the_driver_emergency_stop_sets_the_hold():
    c = commands()
    c.estop_alongside(8, 0.1)
    assert c._drive.estop_pending and c._link.sent == []  # the driver's command answers
    ((cid, job, _),) = c._jobs
    assert cid is None and isinstance(job, EstopJob)
    assert c._drive.on_joystick(STICK, 1, 0.2, live=True) == ZERO
    assert c.patrol.stops == 1


def test_release_of_a_stop_that_never_latched_ends_the_hold():
    c = commands()
    c._estop(Command(7, 'estop', {}), 0.1)
    c._estop_release(Command(9, 'estop_release', {}), 2.0)
    assert not c._drive.estop_pending
    done = c._link.sent[-1]
    assert decode_json(done.element)['msg'] == 'e-stop was not engaged' and not done.negative
    c._drive.on_status(status(2.0))
    assert c._drive.on_joystick(STICK, 1, 2.1, live=True) == STICK


def test_the_negative_answer_leaves_the_hold():
    """GIVE_UP_SEC ends the command with a negative answer; the hold has no timeout."""
    c = commands()
    calls = []
    c._clients = SimpleNamespace(call=lambda *args: calls.append(args[1]) or True)
    c._cfg = SimpleNamespace(commands=SimpleNamespace(call_timeout_sec=2.0))
    c._estop(Command(7, 'estop', {}), 0.0)
    ((_, job, _),) = c._jobs
    assert not c._poll_estop(job, 0.2) and calls == ['control/estop/engage']
    assert c._poll_estop(job, 1.0)
    done = c._link.sent[-1]
    assert done.negative
    assert decode_json(done.element)['msg'] == 'e-stop not confirmed by control/status'
    for counter, now in enumerate((1.5, 3.0, 10.0), 1):
        c._drive.on_status(status(now))
        assert c._drive.estop_pending
        assert c._drive.on_joystick(STICK, counter, now, live=True) == ZERO
