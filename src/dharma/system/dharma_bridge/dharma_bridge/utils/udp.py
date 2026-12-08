"""One non-blocking UDP socket: drained by a timer, answered from the same port."""

from __future__ import annotations

import socket

MAX_DATAGRAM = 65535
MAX_BATCH = 256  # datagrams one drain reads at most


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

    def receive(self) -> list:
        """Return up to MAX_BATCH waiting (data, address) pairs."""
        out = []
        while len(out) < MAX_BATCH:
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
