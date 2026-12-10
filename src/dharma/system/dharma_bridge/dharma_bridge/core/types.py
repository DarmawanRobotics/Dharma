"""Protocol v2 constants: sizes, formats, U functions, type ids, causes and reject reasons."""

from __future__ import annotations

from enum import IntEnum

START = 0x68
VERSION = 2
APCI_SIZE = 16
TAG_SIZE = 16
KEY_SIZE = 32
MAX_COUNTER = 1 << 63  # a counter at or above this is not an APDU
SEGMENT_SIZE = 1200  # stream bytes in one segment
MAX_JSON = 8192  # largest JSON element the robot reads

DEFAULT_STATION = 1
ANY_STATION = 0xFFFF  # what a handheld sends: whichever robot is at this address

NEGATIVE = 0x40  # cause bit: refused or failed
CAUSE_MASK = 0x3F


class Format(IntEnum):
    """APCI format byte."""

    I = 0x00  # noqa: E741 (IEC 60870-5-104 name) information: a sealed ASDU
    U = 0x03  # unnumbered: handshake and end of session


class UFunction(IntEnum):
    """Control byte of a U-format APDU."""

    STARTDT_ACT = 0x07  # handheld: Noise message 1
    STARTDT_CON = 0x0B  # robot: Noise message 2
    STARTDT_REJ = 0x0F  # robot: one reason byte, not sealed
    STOPDT_ACT = 0x13  # either side: sealed, empty


class Reject(IntEnum):
    """Reason byte of a STARTDT rej."""

    KEY = 1  # the handshake did not authenticate
    VERSION = 2  # another protocol version


class TypeId(IntEnum):
    """ASDU type identification (1..44 monitor direction, 45..127 control direction)."""

    M_RS_NA_1 = 1  # robot state, JSON
    M_CF_NA_1 = 2  # camera frame, segment of a JPEG
    M_LS_NA_1 = 3  # lidar scan, segment of int16 x, y, z in cm
    M_RP_NA_1 = 4  # route points, segment of the route JSON
    M_LM_NA_1 = 5  # lidar map, segment of int16 x, y, z in cm (map frame)
    M_FV_NA_1 = 6  # protective field view, segment of JSON
    M_NP_NA_1 = 7  # controller plan, segment of float32 LE x, y pairs (map frame)
    M_SC_NA_1 = 8  # side-camera obstacles, segment of JSON (base frame)
    C_JS_NA_1 = 45  # joystick: vx, vy, wz float32
    C_PT_NA_1 = 46  # pan-tilt-zoom: three float32 in -1..1
    C_NC_NA_1 = 47  # named command, JSON
    C_SS_NA_1 = 48  # stream selection, JSON
    C_SO_NA_1 = 100  # session open, JSON
    C_TS_NA_1 = 104  # test: uint64 milliseconds that come back


class Cause(IntEnum):
    """Cause of transmission (bits 0..5)."""

    PERIODIC = 1
    SPONTANEOUS = 3
    REQUEST = 5
    ACTIVATION = 6
    ACTIVATION_CON = 7
    ACTIVATION_TERM = 10


BULK = frozenset(
    {
        TypeId.M_CF_NA_1,
        TypeId.M_LS_NA_1,
        TypeId.M_RP_NA_1,
        TypeId.M_LM_NA_1,
        TypeId.M_FV_NA_1,
        TypeId.M_NP_NA_1,
        TypeId.M_SC_NA_1,
    }
)
"""Segments of the camera, lidar, route, map, field, plan and side-camera streams: best effort."""
TOS_EF = 0xB8  # IP TOS of every datagram but a bulk segment: DSCP 46, expedited forwarding
TOS_BULK = 0x00  # IP TOS of a bulk segment: DSCP 0, best effort
