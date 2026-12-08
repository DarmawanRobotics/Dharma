"""The cameras: the welcome's WebRTC offer, the RTSP source of ffmpeg and its JPEG stream."""

from __future__ import annotations

import re
from urllib.parse import quote

SOI = b'\xff\xd8'  # start of image
EOI = b'\xff\xd9'  # end of image
MAX_JPEG = 4 << 20  # bytes without an end of image: the stream is broken, start again
USERINFO = re.compile(r'([A-Za-z][A-Za-z0-9+.-]*://)[^/\s@]+@')  # rtsp://user:password@
HIDDEN = '***'


def video_offer(host: str, port: int, cameras, paths, user: str = '', token: str = ''):
    """Return the welcome's video object (MediaMTX WHEP), or None without a host or camera."""
    if not host or not cameras:
        return None
    offer = {'host': host, 'port': port, 'path': paths[0], 'paths': dict(zip(cameras, paths))}
    if user:
        offer.update(user=user, token=token)
    else:
        offer['auth'] = 'none'  # MediaMTX reads without credentials: the app sends none
    return offer


def rtsp_url(host: str, port: int, path: str, user: str = '', password: str = '') -> str:
    """Return the RTSP address of a camera, with the credentials only when there is a user."""
    auth = f'{quote(user, safe="")}:{quote(password, safe="")}@' if user else ''
    return f'rtsp://{auth}{host}:{port}/{path}'


def ffmpeg_command(url: str, fps: float, width: int, quality: int) -> list:
    """Return ffmpeg's arguments: the RTSP stream as JPEGs of width at fps on its output."""
    # The fallback view affords a cheaper decode (no deblocking filter, the decoder's fast
    # shortcuts) and scaler: on the S10, 42 % instead of 51 % of an A55 core per stream.
    return [
        'ffmpeg', '-nostdin', '-loglevel', 'error',
        '-rtsp_transport', 'tcp', '-fflags', 'nobuffer', '-flags', 'low_delay',
        '-skip_loop_filter', 'all', '-flags2', 'fast', '-i', url,
        '-an', '-vf', f'fps={fps:g},scale={width}:-2:flags=fast_bilinear',
        '-c:v', 'mjpeg', '-q:v', str(quality), '-f', 'image2pipe', 'pipe:1',
    ]  # fmt: skip


def redact(text: str, secrets=()) -> str:
    """Return text without credentials: those of an address and every secret, also quoted."""
    text = USERINFO.sub(rf'\g<1>{HIDDEN}@', text)
    for secret in filter(None, secrets):
        for form in (secret, quote(secret, safe='')):
            text = text.replace(form, HIDDEN)
    return text


class JpegSplitter:
    """Cut ffmpeg's image2pipe output into whole JPEGs, from SOI (FF D8) to EOI (FF D9)."""

    def __init__(self, max_bytes: int = MAX_JPEG):
        self.max_bytes = max_bytes
        self._data = bytearray()
        self._searched = 0  # the end of image is not before this offset

    def feed(self, chunk: bytes) -> list:
        """Add bytes of the stream and return the JPEGs they complete, oldest first."""
        self._data += chunk
        images = []
        while True:
            start = self._data.find(SOI)
            if start < 0:  # keep a last FF: it may begin the next start of image
                del self._data[: max(0, len(self._data) - 1)]
                self._searched = 0
                return images
            if start:
                del self._data[:start]
                self._searched = 0
            # ffmpeg's entropy-coded data stuffs every FF: no FF D9 before the end of the image
            end = self._data.find(EOI, max(len(SOI), self._searched))
            if end < 0:
                self._searched = max(len(SOI), len(self._data) - 1)
                if len(self._data) > self.max_bytes:
                    self._data.clear()
                    self._searched = 0
                return images
            images.append(bytes(self._data[: end + len(EOI)]))
            del self._data[: end + len(EOI)]
            self._searched = 0
