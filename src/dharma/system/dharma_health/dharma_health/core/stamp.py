"""Header stamp of a serialized message without deserialising it (cheap even for clouds)."""

from __future__ import annotations

import struct

# CDR representation identifiers with a plain layout: CDR_BE, CDR_LE, CDR2_BE, CDR2_LE.
_PLAIN = {0x0000: '>', 0x0001: '<', 0x0006: '>', 0x0007: '<'}


def cdr_stamp(data: bytes) -> float | None:
    """Return the header stamp (s) of a CDR message that starts with std_msgs/Header, or None."""
    if len(data) < 12:
        return None
    order = _PLAIN.get(struct.unpack_from('>H', data, 0)[0])
    if order is None:
        return None
    sec, nanosec = struct.unpack_from(f'{order}iI', data, 4)
    if nanosec >= 1_000_000_000:
        return None
    return sec + nanosec * 1e-9


def starts_with_header(fields: dict) -> bool:
    """Return True when the first field of a message type (field -> type) is a Header."""
    first = next(iter(fields.items()), None)
    return first is not None and first[1] in ('std_msgs/Header', 'std_msgs/msg/Header')
