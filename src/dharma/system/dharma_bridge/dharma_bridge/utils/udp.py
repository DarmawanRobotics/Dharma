"""One non-blocking UDP socket: drained by a timer, answered from the same port."""

from __future__ import annotations

import socket

MAX_DATAGRAM = 65535


class Udp:
    """A bound, non-blocking IPv4 datagram socket."""

    def __init__(self, address: str, port: int):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.sock.bind((address, port))

    @property
    def port(self) -> int:
        """The bound port."""
        return self.sock.getsockname()[1]

    def receive(self, limit: int = 256) -> list:
        """Return up to limit waiting (data, address) pairs."""
        out = []
        while len(out) < limit:
            try:
                out.append(self.sock.recvfrom(MAX_DATAGRAM))
            except OSError:  # nothing waiting, or an ICMP error of an earlier send
                break
        return out

    def send(self, data: bytes, address: tuple) -> bool:
        """Send one datagram; False when the system refused it."""
        try:
            self.sock.sendto(data, address)
        except OSError:
            return False
        return True

    def close(self):
        """Close the socket."""
        self.sock.close()
