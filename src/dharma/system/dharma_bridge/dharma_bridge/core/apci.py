"""APCI: the 16-byte header of every datagram."""

from __future__ import annotations

from dataclasses import dataclass
import struct

from dharma_bridge.core.types import APCI_SIZE, MAX_COUNTER, START, VERSION

LAYOUT = struct.Struct('<BBBBIQ')


@dataclass(frozen=True)
class Apci:
    """One APCI; control is the U function or 0 for the I format."""

    format: int
    control: int
    session: int
    counter: int
    version: int = VERSION

    def encode(self) -> bytes:
        """Return the 16 bytes."""
        return LAYOUT.pack(
            START, self.version, self.format, self.control, self.session, self.counter
        )


def parse_apci(data: bytes) -> Apci | None:
    """Return the APCI at the start of data, or None when data is not an APDU."""
    if len(data) < APCI_SIZE or data[0] != START:
        return None
    _, version, fmt, control, session, counter = LAYOUT.unpack_from(data)
    if counter >= MAX_COUNTER:
        return None
    return Apci(fmt, control, session, counter, version)
