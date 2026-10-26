"""The simulated dock: the tag camera (view, range, walls) and the dock station services."""

from __future__ import annotations

from dataclasses import replace
import math
from pathlib import Path

import numpy as np
import pytest

from dharma_sim.core.body import Twist
from dharma_sim.core.config import CameraConfig, SimConfig
from dharma_sim.core.dock import DockSpec, DockStation, TagCamera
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
    seen = camera().detections(pose)
    assert set(seen) == {'charging_dock'}
    tag_in_map = compose(pose.to_matrix(), seen['charging_dock'])
    assert tag_in_map[:3, 3] == pytest.approx([-6.0, 0.0, 0.3], abs=1e-9)
    assert tag_in_map[:2, 2] == pytest.approx([1.0, 0.0], abs=1e-9)  # z toward the viewer


def test_camera_misses_tags_behind_out_of_range_too_close_or_hidden():
    assert not camera().detections(Pose2D(-4.5, 0.0, 0.0))  # facing away
    assert not camera().detections(Pose2D(-5.85, 0.0, math.pi))  # closer than range_min
    far = replace(EXACT, range_max=1.0)
    assert not camera(far).detections(Pose2D(-4.5, 0.0, math.pi))
    # from the shops' east side the block of shops hides the west wall
    assert not camera(replace(EXACT, range_max=20.0)).detections(Pose2D(4.5, 0.0, math.pi))
    rear = replace(EXACT, yaw_deg=180.0)
    assert set(camera(rear).detections(Pose2D(-4.5, 0.0, 0.0))) == {'charging_dock'}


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
