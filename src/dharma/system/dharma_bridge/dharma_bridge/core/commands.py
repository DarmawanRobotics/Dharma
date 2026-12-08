"""Named commands: the activation, the answers, and a ledger that answers each id once."""

from __future__ import annotations

from collections import OrderedDict
from dataclasses import dataclass, field
import math

from dharma_bridge.core.asdu import Asdu
from dharma_bridge.core.elements import decode_json, encode_json
from dharma_bridge.core.types import NEGATIVE, Cause, TypeId

LEDGER_SIZE = 200
RUNNING = 'running'
ROBOT_COMMAND = 'robot_command'
DRIVER_ESTOP = 'emergency_stop'  # the driver's soft stop: Dharma's e-stop is requested too


@dataclass(frozen=True)
class Command:
    """One named command of the handheld."""

    id: int
    name: str
    args: dict = field(default_factory=dict)


def parse_command(element: bytes) -> Command | None:
    """Return the command, or None unless id is an integer, name a text and args an object."""
    body = decode_json(element)
    if body is None:
        return None
    cid, name, args = body.get('id'), body.get('name'), body.get('args')
    if not isinstance(cid, int) or isinstance(cid, bool) or not isinstance(name, str):
        return None
    if args is None:
        args = {}
    if not isinstance(args, dict):
        return None
    return Command(cid, name, args)


def driver_estop(command: Command) -> bool:
    """Return True for the driver's emergency_stop: as its own name or as robot_command {name}."""
    if command.name == ROBOT_COMMAND:
        return command.args.get('name') == DRIVER_ESTOP
    return command.name == DRIVER_ESTOP


def confirmation(cid: int) -> Asdu:
    """Return the activation confirmation: the robot is running the command."""
    return Asdu(TypeId.C_NC_NA_1, Cause.ACTIVATION_CON, ((0, encode_json({'id': cid})),))


def termination(cid: int, ok: bool, msg: str, data=None) -> Asdu:
    """Return the activation termination; negative when the command failed or was refused."""
    body = {'id': cid, 'msg': msg}
    if data is not None:
        body['data'] = data
    cause = Cause.ACTIVATION_TERM | (0 if ok else NEGATIVE)
    return Asdu(TypeId.C_NC_NA_1, cause, ((0, encode_json(body)),))


class Ledger:
    """Answers by id for one session: a repeat gets 'running' again or the cached result."""

    def __init__(self, size: int = LEDGER_SIZE):
        self.size = size
        self._entries: OrderedDict = OrderedDict()  # id -> RUNNING or the termination

    def __len__(self) -> int:
        return len(self._entries)

    def answer(self, cid: int) -> Asdu | None:
        """Return the answer to repeat for a known id, or None for a new one."""
        entry = self._entries.get(cid)
        if entry is None:
            return None
        return confirmation(cid) if entry == RUNNING else entry

    def begin(self, cid: int):
        """Record that the command with this id is running."""
        self._store(cid, RUNNING)

    def finish(self, cid: int, ok: bool, msg: str, data=None) -> Asdu:
        """Record and return the termination of a command."""
        done = termination(cid, ok, msg, data)
        self._store(cid, done)
        return done

    def _store(self, cid: int, entry):
        self._entries[cid] = entry
        self._entries.move_to_end(cid)
        while len(self._entries) > self.size:
            self._entries.popitem(last=False)


def speed_refusal(value, speed) -> str | None:
    """Return why nav_speed value is refused, or None; speed is the follower's current Speed."""
    if speed is None:
        return 'navigation is not running'
    if not isinstance(value, (int, float)) or isinstance(value, bool) or not math.isfinite(value):
        return 'speed must be a number'
    if not speed.min <= value <= speed.max:
        return f'speed must be within {speed.min}..{speed.max} m/s'
    return None


def remote_avoidance_refusal(on) -> str | None:
    """Return why remote_avoidance {on} is refused, or None: on must be true or false."""
    return None if isinstance(on, bool) else 'remote_avoidance needs args.on (true or false)'


def robot_command_refusal(name, offered) -> str | None:
    """Return why robot_command {name} is refused, or None: only a name of the robot's list."""
    if not isinstance(name, str) or not name:
        return 'robot_command needs args.name'
    if name not in offered:
        return f'not a robot command: {name}'
    return None
