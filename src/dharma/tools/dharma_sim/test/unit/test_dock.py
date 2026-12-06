"""The simulated dock: the tag camera (view, range, walls) and the dock station services."""

from __future__ import annotations

from dataclasses import replace
import math
from pathlib import Path

import numpy as np
import pytest

from dharma_sim.core.body import Twist
from dharma_sim.core.config import CameraConfig, LatencyConfig, SimConfig
from dharma_sim.core.dock import DockSpec, DockStation, TagCamera
from dharma_sim.core.scenario import scenario_from_dict
from dharma_sim.core.simulation import Simulation
from dharma_sim.core.world import World
from dharma_utils.math import Pose2D, compose, default_rng
from dharma_utils.robot import RobotProfile

WORLD = World.from_yaml(str(Path(__file__).resolve().parents[2] / 'config/worlds/mall_loop.yaml'))
EXACT = replace(CameraConfig(), noise_m=0.0)


def camera(config=EXACT):
    return TagCamera(config, WORLD, default_rng(0))


def test_camera_sees_the_dock_tag_in_front_with_the_world_convention():
    pose = Pose2D(-4.5, 0.0, math.pi)  # 1.5 m in front of the west wall, facing it
    cam = camera()
    seen = cam.detections(pose)
    assert set(seen) == {'charging_dock'}
    tag_in_map = compose(pose.to_matrix(), cam.base_camera, seen['charging_dock'])
    assert tag_in_map[:3, 3] == pytest.approx([-6.0, 0.0, 0.3], abs=1e-9)
    assert tag_in_map[:2, 2] == pytest.approx([1.0, 0.0], abs=1e-9)  # z toward the viewer


def test_default_camera_sees_every_world_tag():
    """A9: no list of tags to publish: the camera sees base_map like the dock tag."""
    cam = TagCamera(replace(CameraConfig(), noise_m=0.0), WORLD, default_rng(0))
    assert set(cam.detections(Pose2D(4.5, -3.0, 0.0))) == {'base_map'}  # 1.5 m in front


def test_camera_reports_the_tag_in_its_optical_frame_like_a_detector():
    cam = camera()
    assert cam.base_camera[:3, 3] == pytest.approx([0.30, 0.0, 0.25])  # camera.mount_xyz
    assert cam.base_camera[:3, 0] == pytest.approx([0.0, -1.0, 0.0], abs=1e-12)  # x: right
    assert cam.base_camera[:3, 1] == pytest.approx([0.0, 0.0, -1.0], abs=1e-12)  # y: down
    assert cam.base_camera[:3, 2] == pytest.approx([1.0, 0.0, 0.0], abs=1e-12)  # z: ahead
    seen = cam.detections(Pose2D(-4.5, 0.0, math.pi))['charging_dock']
    # the lens is 0.30 m ahead of base_link (1.5 m from the wall) and 0.05 m below the plate
    assert seen[:3, 3] == pytest.approx([0.0, -0.05, 1.2], abs=1e-9)
    assert seen[:3, :3] == pytest.approx(np.diag([-1.0, 1.0, -1.0]), abs=1e-9)  # head-on
    rear = camera(replace(EXACT, yaw_deg=180.0))
    assert rear.base_camera[:3, 2] == pytest.approx([-1.0, 0.0, 0.0], abs=1e-12)
    behind = rear.detections(Pose2D(-4.5, 0.0, 0.0))['charging_dock']
    assert behind[:3, 3] == pytest.approx([0.0, -0.05, 1.8], abs=1e-9)


def test_camera_misses_tags_behind_out_of_range_too_close_or_hidden():
    assert not camera().detections(Pose2D(-4.5, 0.0, 0.0))  # facing away
    assert not camera().detections(Pose2D(-5.85, 0.0, math.pi))  # closer than range_min
    far = replace(EXACT, range_max=1.0)
    assert not camera(far).detections(Pose2D(-4.5, 0.0, math.pi))
    # from the shops' east side the block of shops hides the west wall
    assert not camera(replace(EXACT, range_max=20.0)).detections(Pose2D(4.5, 0.0, math.pi))
    rear = replace(EXACT, yaw_deg=180.0)
    assert set(camera(rear).detections(Pose2D(-4.5, 0.0, 0.0))) == {'charging_dock'}


def test_default_camera_sees_a_tag_from_the_start_within_the_localization_limits():
    # without the true initial pose the stack localizes from a tag in view of the start
    cam = camera(replace(CameraConfig(), noise_m=0.0))
    seen = cam.detections(WORLD.start)
    assert seen, 'no tag in view of the start pose'
    for matrix in seen.values():
        tag = compose(WORLD.start.to_matrix(), cam.base_camera, matrix)
        lens = compose(WORLD.start.to_matrix(), cam.base_camera)
        dx, dy = tag[:2, 3] - lens[:2, 3]
        distance = math.hypot(dx, dy)
        incidence = math.degrees(math.acos(-(tag[0, 2] * dx + tag[1, 2] * dy) / distance))
        # dharma_localization ignores tags beyond 4 m or seen more obliquely than 60 deg
        assert distance <= 4.0 and incidence <= 55.0


def test_tags_carry_the_stamp_and_the_view_of_the_image():
    latency = replace(LatencyConfig(), camera_sec=0.2)
    sim = Simulation(replace(SimConfig(), camera=EXACT, latency=latency), RobotProfile(), WORLD)
    assert sim.tag_detections(0.0) is None  # no image before the first step
    sim.body.pose = Pose2D(-4.5, 0.0, math.pi)  # facing the dock tag
    sim.step(0.0)
    sim.step(0.5)
    sim.body.pose = Pose2D(-4.5, 0.0, 0.0)  # turned away
    sim.step(0.6)
    sample = sim.tag_detections(0.7)  # the image of 0.5: the tag was still in view
    assert sample.stamp == pytest.approx(0.5) and set(sample.tags) == {'charging_dock'}
    late = sim.tag_detections(0.8)
    assert late.stamp == pytest.approx(0.6) and not late.tags
    blind = scenario_from_dict({'dropouts': [{'start': 0.0, 'duration': 9.0, 'sensor': 'all'}]})
    silent = Simulation(SimConfig(), RobotProfile(), WORLD, blind)
    silent.step(0.0)
    assert silent.tag_detections(0.5) is None


def test_default_camera_latency_leaves_time_for_the_odometry_of_the_image():
    # a detection arrives after the odometry of its stamp: usable at once, never extrapolated
    config = SimConfig()
    assert config.latency.camera_sec > 1.0 / config.odom_rate_hz + config.latency.odometry_sec


def test_station_charges_only_sitting_on_the_contacts():
    station = DockStation(DockSpec.from_dict(WORLD.dock), WORLD)
    contact = station.contact
    assert contact.x == pytest.approx(-5.25) and contact.y == pytest.approx(0.0)
    assert abs(math.remainder(contact.yaw - math.pi, 2 * math.pi)) < 1e-9
    assert not station.start_charge(contact)[0]  # standing
    assert station.sit()[0]
    ok, message = station.start_charge(Pose2D(contact.x + 0.2, 0.0, math.pi))
    assert not ok and 'not on the dock' in message
    assert station.start_charge(contact)[0] and station.charging
    assert not station.stand()[0]  # charging
    assert station.stop_charge()[0] and station.stand()[0] and not station.sitting


def test_sitting_holds_the_body_and_charging_fills_the_battery():
    config = replace(SimConfig(), charge_per_hour=36.0, battery_drain_per_hour=0.0)
    sim = Simulation(config, RobotProfile(), WORLD)
    sim.body.pose = sim.station.contact
    sim.step(0.0)
    sim.station.sit()
    sim.command(0.0, Twist(0.5, 0.0, 0.0))
    for k in range(1, 11):
        sim.step(0.05 * k)
    assert sim.body.pose.distance(sim.station.contact) < 1e-9  # commands ignored
    start = sim.battery
    assert sim.station.start_charge(sim.body.pose)[0]
    for k in range(11, 31):
        sim.step(0.05 * k)
    assert sim.battery == pytest.approx(start + 0.01, abs=1e-6)  # 36 per hour, 1 s
    assert np.isfinite(sim.battery)
