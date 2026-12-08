"""Camera helpers: the RTSP address, ffmpeg's arguments, redaction and the JPEG splitter."""

from __future__ import annotations

import pytest

from dharma_bridge.core.video import JpegSplitter, ffmpeg_command, redact, rtsp_url

# JPEG-shaped bytes: SOI, data with a stuffed FF 00 and a restart marker, EOI
FIRST = b'\xff\xd8\xff\xe0JFIF\x00' + b'\x12\xff\x00\x34\xff\xd0\x56' + b'\xff\xd9'
SECOND = b'\xff\xd8' + bytes(range(200)) + b'\xff\xd9'


def test_rtsp_url_without_credentials():
    assert rtsp_url('10.21.33.103', 8554, 'video4') == 'rtsp://10.21.33.103:8554/video4'


def test_rtsp_url_with_credentials_quoted():
    url = rtsp_url('cams.local', 8554, 'robot/front', 'view@r', 'p:ss/w%rd')
    assert url == 'rtsp://view%40r:p%3Ass%2Fw%25rd@cams.local:8554/robot/front'


def test_ffmpeg_command_of_the_contract():
    command = ffmpeg_command('rtsp://10.21.33.103:8554/video4', 8.0, 640, 8)
    assert ' '.join(command) == (
        'ffmpeg -nostdin -loglevel error -rtsp_transport tcp -fflags nobuffer -flags low_delay '
        '-i rtsp://10.21.33.103:8554/video4 -an -vf fps=8,scale=640:-2 -c:v mjpeg -q:v 8 '
        '-f image2pipe pipe:1'
    )
    assert 'fps=2.5,' in ffmpeg_command('rtsp://h:1/p', 2.5, 320, 5)[14]


def test_redact_hides_address_credentials_and_secrets():
    text = '[rtsp @ 0x5] rtsp://viewer:p%3Aw@cams:8554/front: 401 Unauthorized (p:w)'
    assert (
        redact(text, ['p:w']) == '[rtsp @ 0x5] rtsp://***@cams:8554/front: 401 Unauthorized (***)'
    )
    assert redact('Connection refused', ['']) == 'Connection refused'


@pytest.mark.parametrize('size', [1, 2, 3, 7, 64, 4096])
def test_splitter_in_any_chunk_size(size):
    stream = b'\x00garbage\xff' + FIRST + SECOND + FIRST
    splitter, images = JpegSplitter(), []
    for at in range(0, len(stream), size):
        images += splitter.feed(stream[at : at + size])
    assert images == [FIRST, SECOND, FIRST]


def test_splitter_waits_for_the_end_of_image():
    splitter = JpegSplitter()
    assert splitter.feed(FIRST[:-1]) == []
    assert splitter.feed(FIRST[-1:] + SECOND[:5]) == [FIRST]
    assert splitter.feed(SECOND[5:]) == [SECOND]


def test_splitter_drops_an_image_without_end_and_recovers():
    splitter = JpegSplitter(max_bytes=100)
    assert splitter.feed(b'\xff\xd8' + bytes(150)) == []
    assert splitter.feed(bytes(10) + SECOND) == [SECOND]
