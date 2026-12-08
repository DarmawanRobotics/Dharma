"""One non-blocking UDP socket: kernel receive stamps, EF by default, waited on by the ingress."""

from __future__ import annotations

import contextlib
import errno
import os
import select
import socket
import struct

from dharma_bridge.core.types import TOS_EF

MAX_DATAGRAM = 65535
MAX_BATCH = 256  # datagrams one receive() reads at most
# Python 3.12 lacks socket.SO_TIMESTAMPNS; it is 35 on x86_64 and aarch64 (asm-generic)
SO_TIMESTAMPNS = getattr(socket, 'SO_TIMESTAMPNS', 35)
TIMESPEC = struct.Struct('@ll')  # the stamp's struct timespec: seconds, nanoseconds
CONTROL_SIZE = socket.CMSG_SPACE(TIMESPEC.size)
TOS = struct.Struct('i')  # an IP_TOS control message carries an int


class Udp:
    """A bound, non-blocking IPv4 datagram socket whose datagrams leave marked EF."""

    def __init__(self, address: str, port: int):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.sock.bind((address, port))
        with contextlib.suppress(OSError):  # unmarked or unstamped where the system refuses
            self.sock.setsockopt(socket.IPPROTO_IP, socket.IP_TOS, TOS_EF)
        with contextlib.suppress(OSError):
            self.sock.setsockopt(socket.SOL_SOCKET, SO_TIMESTAMPNS, 1)
        self._wake_in, self._wake_out = os.pipe()  # wake() makes wait() return at once
        os.set_blocking(self._wake_in, False)
        os.set_blocking(self._wake_out, False)
        self._poll = select.poll()
        self._poll.register(self.sock, select.POLLIN)
        self._poll.register(self._wake_in, select.POLLIN)

    @property
    def port(self) -> int:
        """The bound port."""
        return self.sock.getsockname()[1]

    def receive(self) -> list:
        """Return up to MAX_BATCH waiting (data, address, stamp_ns); see kernel_stamp."""
        out = []
        while len(out) < MAX_BATCH:
            try:
                data, control, _, address = self.sock.recvmsg(MAX_DATAGRAM, CONTROL_SIZE)
            except OSError:  # nothing waiting, or an ICMP error of an earlier send
                break
            out.append((data, address, kernel_stamp(control)))
        return out

    def wait(self, timeout: float) -> bool:
        """Block until a datagram waits (True), or wake() or timeout seconds (False)."""
        waiting = False
        for fd, mask in self._poll.poll(timeout * 1000.0):
            if mask & select.POLLNVAL:  # closed: an error, not a datagram to read for ever
                raise OSError(errno.EBADF, 'udp socket closed')
            if fd == self._wake_in:
                with contextlib.suppress(OSError):
                    os.read(self._wake_in, 4096)
            else:
                waiting = True
        return waiting

    def wake(self):
        """Make the wait() of another thread return now."""
        with contextlib.suppress(OSError):
            os.write(self._wake_out, b'.')

    def send(self, data: bytes, address: tuple, tos: int | None = None) -> bool:
        """Send one datagram, marked tos (None: the socket's EF); False when refused."""
        try:
            if tos is None:
                self.sock.sendto(data, address)
            else:
                control = [(socket.IPPROTO_IP, socket.IP_TOS, TOS.pack(tos))]
                self.sock.sendmsg([data], control, 0, address)
        except OSError:
            return False
        return True

    def close(self):
        """Close the socket and the wake pipe."""
        self.sock.close()
        for fd in (self._wake_in, self._wake_out):
            with contextlib.suppress(OSError):
                os.close(fd)


def kernel_stamp(control) -> int | None:
    """Return the kernel's receive time (CLOCK_REALTIME ns) of a recvmsg, None without it."""
    for level, kind, data in control:
        if level == socket.SOL_SOCKET and kind == SO_TIMESTAMPNS and len(data) >= TIMESPEC.size:
            seconds, nanoseconds = TIMESPEC.unpack_from(data)
            return seconds * 1_000_000_000 + nanoseconds
    return None
