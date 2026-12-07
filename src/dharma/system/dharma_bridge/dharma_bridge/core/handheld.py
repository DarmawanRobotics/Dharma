"""A minimal protocol v2 handheld built from core/, for tests and tools (not the node)."""

from __future__ import annotations

import os
import struct

from dharma_bridge.core.apci import Apci, parse_apci
from dharma_bridge.core.asdu import Asdu, parse_asdu
from dharma_bridge.core.channel import Channel
from dharma_bridge.core.elements import encode_json, encode_time, encode_triple
from dharma_bridge.core.noise import Initiator
from dharma_bridge.core.types import (
    ANY_STATION,
    APCI_SIZE,
    VERSION,
    Cause,
    Format,
    TypeId,
    UFunction,
)


class Handheld:
    """One handheld: makes the handshake, seals what it says and opens what the robot sends."""

    def __init__(self, key: bytes, address=('192.0.2.7', 40000), session: int | None = None):
        self.key = key
        self.address = address
        self.session = session if session is not None else struct.unpack('<I', os.urandom(4))[0]
        self.channel: Channel | None = None
        self._initiator: Initiator | None = None

    def startdt(self, version: int = VERSION) -> bytes:
        """Return a STARTDT act (Noise message 1) for this session."""
        head = Apci(Format.U, UFunction.STARTDT_ACT, self.session, 0, version).encode()
        self._initiator = Initiator(self.key, head)
        return head + self._initiator.message

    def accept(self, reply: bytes) -> bool:
        """Read a STARTDT con; True when the keys are agreed."""
        apci = parse_apci(reply)
        if apci is None or apci.control != UFunction.STARTDT_CON or self._initiator is None:
            return False
        keys = self._initiator.finish(reply[APCI_SIZE:])
        if keys is None:
            return False
        self.channel = Channel(self.session, self.address, keys)
        return True

    def say(self, kind: int, element: bytes, station: int = ANY_STATION) -> bytes:
        """Return a sealed activation of type kind."""
        return self.channel.seal(Asdu(kind, Cause.ACTIVATION, ((0, element),), station).encode())

    def session_open(self, password: str, name: str = 'pad', streams: dict | None = None) -> bytes:
        """Return a session open."""
        body = {'name': name, 'k': password, 'streams': streams or {}}
        return self.say(TypeId.C_SO_NA_1, encode_json(body))

    def command(self, cid: int, name: str, args: dict | None = None) -> bytes:
        """Return a named command."""
        return self.say(TypeId.C_NC_NA_1, encode_json({'id': cid, 'name': name, 'args': args}))

    def joystick(self, vx: float, vy: float, wz: float) -> bytes:
        """Return a joystick ASDU."""
        return self.say(TypeId.C_JS_NA_1, encode_triple(vx, vy, wz))

    def test(self, ms: int) -> bytes:
        """Return a test ASDU."""
        return self.say(TypeId.C_TS_NA_1, encode_time(ms))

    def stop(self) -> bytes:
        """Return a STOPDT act."""
        return self.channel.seal_stop()

    def open(self, datagram: bytes):
        """Return the robot's Asdu, the string 'stop' for a STOPDT act, or None."""
        opened = self.channel.open(datagram) if self.channel else None
        if opened is None:
            return None
        apci, body = opened
        if apci.format == Format.U:
            return 'stop' if apci.control == UFunction.STOPDT_ACT else None
        return parse_asdu(body)
