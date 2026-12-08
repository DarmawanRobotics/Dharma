"""The session's streams: the WebRTC offer, JPEG frames of a fake ffmpeg, the lidar scan."""

from __future__ import annotations

import math
import os
from pathlib import Path
import sys
import time

import numpy as np
import pytest
from rclpy.parameter import Parameter
from rig import PASSWORD, Rig, free_port, secret_params, write_secret
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header

from dharma_bridge.bridge_node import BridgeNode
from dharma_bridge.core.elements import encode_json, join_segments, parse_segment
from dharma_bridge.core.secrets import SecretError
from dharma_bridge.core.types import TypeId
from dharma_utils.ros import SENSOR, TfPublisher
from dharma_utils.ros.pointcloud import xyz_cloud
from dharma_utils.testing import wait_for

JPEG = b'\xff\xd8' + bytes(3000) + b'\xff\xd9'  # three segments
# ffmpeg for the tests: leaves its arguments in run-<pid> beside itself, then a JPEG every 50 ms
FFMPEG = """#!{python}
import os
import sys
import time
from pathlib import Path

args = Path(sys.argv[0]).with_name(f'args-{{os.getpid()}}')
args.write_text(' '.join(sys.argv[1:]))
args.rename(args.with_name(f'run-{{os.getpid()}}'))
end = time.monotonic() + 30.0  # a broken test leaves it running this long at most
while time.monotonic() < end:
    sys.stdout.buffer.write({jpeg!r})
    sys.stdout.flush()
    time.sleep(0.05)
"""
CAMERAS = [
    Parameter('video.host', value='127.0.0.1'),
    Parameter('video.cameras', value=['front', 'rear']),
    Parameter('video.paths', value=['video4', 'video0']),
]
LIDAR = [Parameter('lidar.topic', value='points'), Parameter('lidar.max_points', value=100)]
S10_FIELDS = (('x', 0, 7), ('y', 4, 7), ('z', 8, 7), ('intensity', 12, 7), ('ring', 16, 4))
S10_FIELDS += (('timestamp', 18, 8),)


@pytest.fixture
def ffmpeg(tmp_path, monkeypatch):
    """A fake ffmpeg first on PATH; returns its folder, where each run leaves its arguments."""
    folder = tmp_path / 'bin'
    folder.mkdir()
    script = folder / 'ffmpeg'
    script.write_text(FFMPEG.format(python=sys.executable, jpeg=JPEG))
    script.chmod(0o755)
    monkeypatch.setenv('PATH', f'{folder}{os.pathsep}{os.environ["PATH"]}')
    return folder


@pytest.fixture
def streamed(ros, request, ffmpeg, tmp_path):
    """A bridge with two cameras on 127.0.0.1 and the lidar cloud on points."""
    made = Rig(f's{abs(hash(request.node.name)) % 10**8}', tmp_path, CAMERAS + LIDAR)
    yield made
    made.close()


def runs(folder: Path) -> dict:
    """Return pid -> arguments of every fake ffmpeg started."""
    return {int(path.name[4:]): path.read_text() for path in folder.glob('run-*')}


def alive(pid: int) -> bool:
    """Return True while the process exists (also as a zombie, before it is reaped)."""
    return Path(f'/proc/{pid}').exists()


def connect(rig: Rig, streams: dict):
    """Return a handheld whose session open asked for streams."""
    pad = rig.handheld()
    rig.send(pad.startdt())
    replies = rig.receive(until=bool)
    assert replies and pad.accept(replies[0]), 'no handshake answer'
    rig.send(pad.session_open(PASSWORD, 'pad', streams))
    rig.expect(pad, TypeId.C_SO_NA_1)
    return pad


def select(rig: Rig, pad, **streams):
    rig.send(pad.say(TypeId.C_SS_NA_1, encode_json(streams)))


def frame(rig: Rig, pad, kind: int, timeout: float = 5.0) -> bytes:
    """Return the payload of the first whole frame of type kind."""
    frames, whole = {}, []

    def complete(asdu) -> bool:
        segment = parse_segment(asdu.element)
        parts = frames.setdefault(segment.frame, {})
        parts[segment.index] = segment
        if len(parts) == segment.count:
            whole.append(join_segments(list(parts.values())))
        return bool(whole)

    rig.expect(pad, kind, timeout, complete)
    return whole[0]


def s10_cloud(frame_id: str, xyz) -> PointCloud2:
    """A cloud laid out as the S10's: x, y, z, intensity float32, ring uint16, time float64."""
    point = np.dtype(
        {
            'names': [name for name, _, _ in S10_FIELDS],
            'formats': ['<f4', '<f4', '<f4', '<f4', '<u2', '<f8'],
            'offsets': [offset for _, offset, _ in S10_FIELDS],
            'itemsize': 26,
        }
    )
    points = np.zeros(len(xyz), dtype=point)
    points['x'], points['y'], points['z'] = np.asarray(xyz, dtype=np.float64).T
    msg = PointCloud2(height=1, width=len(xyz), point_step=26, row_step=26 * len(xyz))
    msg.header.frame_id = frame_id
    msg.fields = [PointField(name=n, offset=o, datatype=k, count=1) for n, o, k in S10_FIELDS]
    msg.data = points.tobytes()
    return msg


def test_welcome_offers_webrtc_that_needs_no_credentials(streamed):
    _, welcome = streamed.connect()
    assert welcome['cameras'] == ['front', 'rear']
    assert welcome['video'] == {
        'host': '127.0.0.1',
        'port': 8889,
        'path': 'video4',
        'paths': {'front': 'video4', 'rear': 'video0'},
        'auth': 'none',
    }


def test_welcome_gives_the_video_user_and_its_password_file(ros, tmp_path):
    video = [Parameter('video.user', value='viewer')]
    video += [Parameter('video.password_file', value=write_secret(tmp_path / 'v', 'fake-token'))]
    rig = Rig('svideouser', tmp_path, CAMERAS + video)
    try:
        _, welcome = rig.connect()
    finally:
        rig.close()
    assert welcome['video']['user'] == 'viewer' and welcome['video']['token'] == 'fake-token'
    assert 'auth' not in welcome['video']


def test_refuses_a_video_password_file_others_can_read(ros, tmp_path):
    params = [*secret_params(tmp_path), Parameter('link.port', value=free_port()), *CAMERAS]
    params += [Parameter('video.user', value='viewer')]
    path = write_secret(tmp_path / 'v', 'fake-token', 0o644)
    params += [Parameter('video.password_file', value=path)]
    with pytest.raises(SecretError, match='video password'):
        BridgeNode(namespace='/refusevideo', parameter_overrides=params)


def test_jpeg_frames_of_the_selected_camera_while_wanted(streamed, ffmpeg):
    pad, _ = streamed.connect()
    select(streamed, pad, camera=True, camera_name='rear', camera_fps=5)
    assert frame(streamed, pad, TypeId.M_CF_NA_1) == JPEG
    ((pid, args),) = runs(ffmpeg).items()
    assert '-i rtsp://127.0.0.1:8554/video0 -an -vf fps=5,scale=640:-2:flags=fast_bilinear' in args
    select(streamed, pad, camera=False)
    assert wait_for(lambda: not alive(pid), 5.0)
    assert len(runs(ffmpeg)) == 1


def test_another_camera_sends_its_first_frame_at_once(streamed, ffmpeg):
    pad, _ = streamed.connect()
    select(streamed, pad, camera=True, camera_fps=0.5)  # a JPEG every 2 s
    assert frame(streamed, pad, TypeId.M_CF_NA_1) == JPEG
    switched = time.monotonic()
    select(streamed, pad, camera=True, camera_name='rear', camera_fps=0.5)
    assert frame(streamed, pad, TypeId.M_CF_NA_1) == JPEG
    assert time.monotonic() - switched < 1.5  # not on the front camera's beat, 2 s after it
    assert any(' rtsp://127.0.0.1:8554/video0 ' in args for args in runs(ffmpeg).values())


def test_ffmpeg_ends_with_the_session(streamed, ffmpeg):
    pad = connect(streamed, {'camera': True, 'video': False})
    assert frame(streamed, pad, TypeId.M_CF_NA_1) == JPEG
    ((pid, args),) = runs(ffmpeg).items()
    assert ' rtsp://127.0.0.1:8554/video4 ' in args  # the first camera when none is named
    streamed.send(pad.stop())
    assert wait_for(lambda: not alive(pid), 5.0)


def test_ffmpeg_ends_with_the_node(ros, ffmpeg, tmp_path):
    rig = Rig('sffmpegnode', tmp_path, CAMERAS)
    try:
        pad = connect(rig, {'camera': True, 'camera_fps': 2.5})
        assert frame(rig, pad, TypeId.M_CF_NA_1) == JPEG
    finally:
        rig.close()
    ((pid, args),) = runs(ffmpeg).items()
    assert 'fps=2.5,' in args and not alive(pid)


def test_lidar_scans_in_the_base_frame_while_wanted(streamed):
    helper = streamed.helper.node
    with streamed.paused():
        mount = np.eye(4)
        mount[:3, 3] = (0.1, 0.0, 0.3)  # base_link <- lidar_link
        TfPublisher(helper).send_static([(mount, 'base_link', 'lidar_link')])
        points = helper.create_publisher(PointCloud2, 'points', SENSOR)
        cloud = s10_cloud('lidar_link', [[1.0, 2.0, 0.5], [math.nan, 0.0, 0.0], [-3.0, 0.25, 0.0]])
        helper.create_timer(0.05, lambda: points.publish(cloud))

    def subscribers() -> int:
        return helper.count_subscribers(f'{streamed.ns}/points')

    pad = connect(streamed, {'lidar': True})
    assert wait_for(lambda: subscribers() == 1, 3.0)
    scan = np.frombuffer(frame(streamed, pad, TypeId.M_LS_NA_1), dtype='<i2').reshape(-1, 3)
    assert scan.tolist() == [[110, 200, 80], [-290, 25, 30]]  # cm, the no-return point left out
    select(streamed, pad, lidar=False)
    assert wait_for(lambda: subscribers() == 0, 3.0)
    select(streamed, pad, lidar=True)
    assert wait_for(lambda: subscribers() == 1, 3.0)
    streamed.send(pad.stop())
    assert wait_for(lambda: subscribers() == 0, 3.0)


def test_lidar_scans_of_perceptions_preview_by_default(ros, tmp_path):
    """lidar.topic unset: lidar_sector_node's thinned copy of the LiDAR, never the LiDAR."""
    rig = Rig('slidarpreview', tmp_path)
    try:
        helper = rig.helper.node
        with rig.paused():
            preview = helper.create_publisher(PointCloud2, 'perception/cloud_preview', SENSOR)
            cloud = xyz_cloud(Header(frame_id='base_link'), [[1.0, 2.0, 0.5], [-3.0, 0.25, 0.0]])
            helper.create_timer(0.05, lambda: preview.publish(cloud))
        topic = f'{rig.ns}/perception/cloud_preview'
        assert helper.count_subscribers(topic) == 0  # no session wants the scan yet
        pad = connect(rig, {'lidar': True})
        assert wait_for(lambda: helper.count_subscribers(topic) == 1, 3.0)
        scan = np.frombuffer(frame(rig, pad, TypeId.M_LS_NA_1), dtype='<i2').reshape(-1, 3)
        assert scan.tolist() == [[100, 200, 50], [-300, 25, 0]]
    finally:
        rig.close()
