"""ASDU: type, cause, common address and information objects, with an exact length."""

from __future__ import annotations

from dataclasses import dataclass
import struct

from dharma_bridge.core.types import CAUSE_MASK, DEFAULT_STATION, NEGATIVE

HEAD = struct.Struct('<BBHB')
OBJECT = struct.Struct('<HH')


@dataclass(frozen=True)
class Asdu:
    """One ASDU; objects are (information object address, element) pairs."""

    type: int
    cause: int
    objects: tuple
    station: int = DEFAULT_STATION

    @property
    def negative(self) -> bool:
        """True when the cause carries the negative bit."""
        return bool(self.cause & NEGATIVE)

    @property
    def code(self) -> int:
        """The cause without the negative bit."""
        return self.cause & CAUSE_MASK

    @property
    def element(self) -> bytes:
        """The element of the first object (address 0 today)."""
        return self.objects[0][1]

    def encode(self) -> bytes:
        """Return the bytes of the ASDU."""
        out = [HEAD.pack(self.type, self.cause, self.station, len(self.objects))]
        for address, element in self.objects:
            out += [OBJECT.pack(address, len(element)), bytes(element)]
        return b''.join(out)


def parse_asdu(data: bytes) -> Asdu | None:
    """Return the ASDU, or None unless data is exactly one well-formed ASDU."""
    if len(data) < HEAD.size:
        return None
    kind, cause, station, count = HEAD.unpack_from(data)
    at, objects = HEAD.size, []
    for _ in range(count):
        if at + OBJECT.size > len(data):
            return None
        address, size = OBJECT.unpack_from(data, at)
        at += OBJECT.size
        if at + size > len(data):
            return None
        objects.append((address, bytes(data[at : at + size])))
        at += size
    if at != len(data) or not objects:
        return None
    return Asdu(kind, cause, tuple(objects), station)
