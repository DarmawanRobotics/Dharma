"""The robot's end of the session: handshakes, waiting channels, the live session and its rules."""

from __future__ import annotations

from dataclasses import dataclass
import hmac

from dharma_bridge.core.apci import Apci, parse_apci
from dharma_bridge.core.asdu import Asdu, parse_asdu
from dharma_bridge.core.channel import Channel
from dharma_bridge.core.crypto import random_private
from dharma_bridge.core.elements import decode_json, encode_json
from dharma_bridge.core.noise import respond
from dharma_bridge.core.replay import ReorderGuard
from dharma_bridge.core.types import (
    ANY_STATION,
    APCI_SIZE,
    BULK,
    DEFAULT_STATION,
    KEY_SIZE,
    NEGATIVE,
    TOS_BULK,
    VERSION,
    Cause,
    Format,
    Reject,
    TypeId,
    UFunction,
)

MAX_NAME = 64  # characters of a handheld name kept for the busy answer and the logs


@dataclass(frozen=True)
class Opened:
    """The live session was opened (fresh: a new channel) or its session open came again."""

    name: str
    streams: dict
    fresh: bool


@dataclass(frozen=True)
class Message:
    """An authentic activation of the live session, with its counter."""

    asdu: Asdu
    counter: int


@dataclass(frozen=True)
class Ended:
    """The live session ended: stop, timeout, replaced or the reason given to end()."""

    name: str
    reason: str


@dataclass(frozen=True)
class Refused:
    """Something was refused: key, version, denied, busy or station."""

    address: tuple
    reason: str


class Waiting:
    """A handshake that waits for its session open."""

    def __init__(self, channel: Channel, request: bytes, reply: bytes, since: float, grace: float):
        self.channel, self.request, self.reply, self.since = channel, request, reply, since
        self.guard = ReorderGuard(grace)


class Live(Waiting):
    """The session that drives the robot."""

    def __init__(self, waiting: Waiting, name: str, now: float):
        super().__init__(waiting.channel, waiting.request, waiting.reply, waiting.since, 0.0)
        self.guard = waiting.guard
        self.name = name
        self.heard = now

    @property
    def address(self) -> tuple:
        """Where the handheld sends from."""
        return self.channel.address


class Link:
    """Answers handshakes, opens sealed APDUs and keeps at most one live session (no sockets)."""

    def __init__(
        self,
        key: bytes,
        password: str,
        *,
        station: int = DEFAULT_STATION,
        session_timeout_sec: float = 3.0,
        busy_window_sec: float = 3.0,
        waiting_max: int = 8,
        patience_sec: float = 10.0,
        reorder_grace_sec: float = 0.25,
        handshake_gap_sec: float = 0.2,
        random=random_private,
    ):
        if len(key) != KEY_SIZE:
            raise ValueError(f'the key must be {KEY_SIZE} bytes')
        if not password:
            raise ValueError('a password is required')
        self._key, self._password = key, password.encode('utf-8')
        self.station = station
        self.session_timeout_sec, self.busy_window_sec = session_timeout_sec, busy_window_sec
        self.waiting_max, self.patience_sec = waiting_max, patience_sec
        self.reorder_grace_sec, self.handshake_gap_sec = reorder_grace_sec, handshake_gap_sec
        self._random = random
        self.live: Live | None = None
        self.waiting: dict = {}  # (address, session) -> Waiting
        self._outbox: list = []
        self._last_handshake: dict = {}  # ip -> when its last new key agreement was made

    # outputs ------------------------------------------------------------------------------

    def take(self) -> list:
        """Return and clear the datagrams to send, as (bytes, address, IP TOS or None)."""
        out, self._outbox = self._outbox, []
        return out

    def send(self, asdu: Asdu) -> bool:
        """Seal asdu on the live session; False when there is none."""
        if self.live is None:
            return False
        tos = TOS_BULK if asdu.type in BULK else None  # None: the socket's EF
        self._outbox.append((self.live.channel.seal(asdu.encode()), self.live.address, tos))
        return True

    def end(self, reason: str, notify: bool = False) -> list:
        """End the live session; notify sends a STOPDT act first."""
        if self.live is None:
            return []
        live, self.live = self.live, None
        if notify:
            self._outbox.append((live.channel.seal_stop(), live.address, None))
        return [Ended(live.name, reason)]

    # inputs -------------------------------------------------------------------------------

    def tick(self, now: float) -> list:
        """Expire waiting channels and a silent live session."""
        self.waiting = {k: w for k, w in self.waiting.items() if now - w.since < self.patience_sec}
        if self.live is not None and now - self.live.heard > self.session_timeout_sec:
            return self.end('timeout')
        return []

    def receive(self, data: bytes, address: tuple, now: float) -> list:
        """Handle one datagram (an APDU or not) and return the events it caused."""
        apci = parse_apci(data)
        if apci is None:
            return []
        if apci.format == Format.U and apci.control == UFunction.STARTDT_ACT:
            return self._handshake(data, apci, address, now)
        if apci.version != VERSION:
            return []
        entry = self._entry(apci, address)
        if entry is None or not entry.guard.allows(apci.counter, now):
            return []
        opened = entry.channel.open(data)
        if opened is None:
            return []
        entry.guard.note(apci.counter, now)
        return self._body(entry, apci, opened[1], now)

    def _entry(self, apci: Apci, address: tuple) -> Waiting | None:
        """Return the live session or the waiting channel a datagram belongs to."""
        live = self.live
        if live is not None and (live.channel.session, live.address) == (apci.session, address):
            return live
        return self.waiting.get((address, apci.session))

    def _body(self, entry: Waiting, apci: Apci, body: bytes, now: float) -> list:
        """Handle the opened body of an authentic APDU."""
        if apci.format == Format.U:
            return self._stop(entry) if apci.control == UFunction.STOPDT_ACT and not body else []
        asdu = parse_asdu(body) if apci.format == Format.I else None
        if asdu is None:
            return []
        return self._activation(entry, asdu, apci.counter, now)

    def _activation(self, entry: Waiting, asdu: Asdu, counter: int, now: float) -> list:
        """Filter the station and the cause, then open the session or pass the message on."""
        if asdu.station not in (self.station, ANY_STATION):
            return [Refused(entry.channel.address, 'station')]
        if asdu.code != Cause.ACTIVATION or asdu.negative:
            return []
        if asdu.type == TypeId.C_SO_NA_1:
            return self._session_open(entry, asdu, now)
        if entry is not self.live:
            return []  # nothing but the session open over a waiting channel
        entry.heard = now
        return [Message(asdu, counter)]

    # handshake ----------------------------------------------------------------------------

    def _handshake(self, data: bytes, apci: Apci, address: tuple, now: float) -> list:
        if apci.version != VERSION:
            self._reject(apci.session, address, Reject.VERSION)
            return [Refused(address, 'version')]
        ended = self.tick(now)  # a silent live session ends here: the node sees it end
        return ended + self._answer(data, apci, address, now)

    def _answer(self, data: bytes, apci: Apci, address: tuple, now: float) -> list:
        """Answer a STARTDT act of this version: a waiting channel, or a refusal."""
        known = self.waiting.get((address, apci.session))
        if known is not None and known.request == data:
            self._outbox.append((known.reply, address, None))  # the same request: same answer
            return []
        last = self._last_handshake.get(address[0])
        if last is not None and now - last < self.handshake_gap_sec:
            return []
        self._last_handshake = {
            ip: t for ip, t in self._last_handshake.items() if now - t < self.handshake_gap_sec
        }
        self._last_handshake[address[0]] = now
        answer = respond(self._key, data[:APCI_SIZE], data[APCI_SIZE:], self._random())
        if answer is None:
            self._reject(apci.session, address, Reject.KEY)
            return [Refused(address, 'key')]
        message, keys = answer
        while len(self.waiting) >= self.waiting_max:
            del self.waiting[min(self.waiting, key=lambda k: self.waiting[k].since)]
        reply = Apci(Format.U, UFunction.STARTDT_CON, apci.session, 0).encode() + message
        channel = Channel(apci.session, address, keys)
        self.waiting[(address, apci.session)] = Waiting(
            channel, bytes(data), reply, now, self.reorder_grace_sec
        )
        self._outbox.append((reply, address, None))
        return []

    def _reject(self, session: int, address: tuple, reason: int):
        head = Apci(Format.U, UFunction.STARTDT_REJ, session, 0).encode()
        self._outbox.append((head + bytes([reason]), address, None))

    # session ------------------------------------------------------------------------------

    def _session_open(self, entry: Waiting, asdu: Asdu, now: float) -> list:
        request = decode_json(asdu.element)
        if request is None:
            return []
        address = entry.channel.address
        password = request.get('k')
        good = isinstance(password, str) and hmac.compare_digest(
            password.encode('utf-8'), self._password
        )
        if not good:
            self._refuse(entry, {'reason': 'denied'})
            return [Refused(address, 'denied')]
        name = str(request.get('name') or 'handheld')[:MAX_NAME]
        streams = request.get('streams') if isinstance(request.get('streams'), dict) else {}
        if entry is self.live:
            entry.heard = now
            return [Opened(name, streams, False)]
        live, events = self.live, []
        other = live is not None and live.address[0] != address[0]
        if other and now - live.heard < self.busy_window_sec:
            self._refuse(entry, {'reason': 'busy', 'msg': live.name})
            return [Refused(address, 'busy')]
        if live is not None:
            events = self.end('replaced')
        self.waiting = {k: w for k, w in self.waiting.items() if w is not entry}
        self.live = Live(entry, name, now)
        return [*events, Opened(name, streams, True)]

    def _refuse(self, entry: Waiting, answer: dict):
        asdu = Asdu(TypeId.C_SO_NA_1, Cause.ACTIVATION_CON | NEGATIVE, ((0, encode_json(answer)),))
        self._outbox.append((entry.channel.seal(asdu.encode()), entry.channel.address, None))
        self.waiting = {k: w for k, w in self.waiting.items() if w is not entry}

    def _stop(self, entry: Waiting) -> list:
        if entry is self.live:
            return self.end('stop')
        self.waiting = {k: w for k, w in self.waiting.items() if w is not entry}
        return []
