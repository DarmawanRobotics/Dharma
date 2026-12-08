"""One session's keys and counters at the robot: seal outgoing APDUs, open incoming ones."""

from __future__ import annotations

from dharma_bridge.core.apci import Apci, parse_apci
from dharma_bridge.core.crypto import Aead, nonce
from dharma_bridge.core.noise import SessionKeys
from dharma_bridge.core.replay import ReplayWindow
from dharma_bridge.core.types import APCI_SIZE, MAX_COUNTER, VERSION, Format, UFunction


class CounterExhaustedError(RuntimeError):
    """The sending counter reached 2^63: the session must end."""


class Channel:
    """Sealed transport of one session (ChaCha20-Poly1305, the APCI as associated data)."""

    def __init__(self, session: int, address: tuple, keys: SessionKeys):
        self.session = session
        self.address = address
        self.keys = keys
        self.counter = 0  # next sending counter
        self.window = ReplayWindow()
        self._sealer, self._opener = Aead(keys.send), Aead(keys.receive)  # one per direction

    def seal(self, asdu: bytes) -> bytes:
        """Return an I-format datagram carrying asdu."""
        return self._seal(Format.I, 0, asdu)

    def seal_stop(self) -> bytes:
        """Return a STOPDT act datagram (sealed, empty)."""
        return self._seal(Format.U, UFunction.STOPDT_ACT, b'')

    def open(self, datagram: bytes):
        """Return (Apci, body), or None when the datagram is foreign, replayed, old or forged."""
        apci = parse_apci(datagram)
        if apci is None or apci.version != VERSION or apci.session != self.session:
            return None
        if not self.window.fresh(apci.counter):
            return None
        head = bytes(datagram[:APCI_SIZE])
        body = self._opener.open(nonce(apci.counter), head, datagram[APCI_SIZE:])
        if body is None:
            return None
        self.window.mark(apci.counter)
        return apci, body

    def _seal(self, fmt: int, control: int, body: bytes) -> bytes:
        if self.counter >= MAX_COUNTER:
            raise CounterExhaustedError(f'session {self.session}: counter at 2^63')
        head = Apci(fmt, control, self.session, self.counter).encode()
        sealed = self._sealer.seal(nonce(self.counter), head, body)
        self.counter += 1
        return head + sealed
