"""Avoidance modes are plugins: the built-ins, configuration checks and a third-party mode."""

from __future__ import annotations

from dataclasses import dataclass, replace

import pytest
from rig import ROBOT, Rig
from sim import route_of, straight_route

from dharma_navigation.console import nodes
from dharma_navigation.core.avoidance.base import AvoidanceOut
from dharma_navigation.core.avoidance_modes import (
    AVOIDANCE_MODES,
    AvoidanceMode,
    NoConfig,
    OffMode,
    PathShiftMode,
    ReactiveMode,
)
from dharma_navigation.core.config.follower import FollowerConfig
from dharma_navigation.core.config.kinematics import for_robot
from dharma_navigation.core.controllers import CONTROLLERS
from dharma_utils.config import ConfigError, build, entries, param
from dharma_utils.plugins import entry_points

DIFF = replace(ROBOT, kinematics='diff', limits=replace(ROBOT.limits, max_vy=0.0))
BUILTIN = ['off', 'path_shift', 'reactive']


class CreepMode(AvoidanceMode):
    """A third-party mode: half the controller's speed, no navigation/avoidance needed."""

    needs_avoidance = False
    calls = 0

    def command(self, controller, request, avoidance):
        """Return the controller's command at half speed."""
        CreepMode.calls += 1
        return controller.update(request).scaled(0.5)


class SideMode(AvoidanceMode):
    """A third-party mode that needs a strafing robot."""

    needs_strafe = True


@dataclass(frozen=True)
class TunedConfig:
    """Parameters of TunedMode."""

    scale: float = param(0.5, min=0.0, max=1.0, doc='fraction of the controller speed')


class TunedMode(AvoidanceMode):
    """A third-party mode with parameters (tuned.*): the controller's speed times scale."""

    Config = TunedConfig
    needs_avoidance = False

    def command(self, controller, request, avoidance):
        """Return the controller's command scaled by the configured fraction."""
        return controller.update(request).scaled(self.config.scale)


class NotAMode:
    """Not an AvoidanceMode."""


@pytest.fixture
def plugged(tmp_path, monkeypatch):
    """Install a distribution with entry points in dharma.avoidance_modes for this test."""
    dist = tmp_path / 'dharma_mode_plugin-1.0.dist-info'
    dist.mkdir()
    (dist / 'METADATA').write_text('Metadata-Version: 2.1\nName: dharma-mode-plugin\nVersion: 1\n')
    (dist / 'entry_points.txt').write_text(
        f'[dharma.avoidance_modes]\ncreep = {__name__}:CreepMode\nside = {__name__}:SideMode\n'
        f'tuned = {__name__}:TunedMode\n'
    )
    monkeypatch.syspath_prepend(str(tmp_path))
    # discover again, and forget the plugin after the test
    monkeypatch.setattr(AVOIDANCE_MODES, '_classes', dict(AVOIDANCE_MODES._classes))
    monkeypatch.setattr(AVOIDANCE_MODES, '_loaded', False)
    CreepMode.calls = 0
    return AVOIDANCE_MODES


def test_every_builtin_is_registered():
    assert AVOIDANCE_MODES.group == 'dharma.avoidance_modes'
    assert AVOIDANCE_MODES.names() == BUILTIN
    assert AVOIDANCE_MODES.get('path_shift') is PathShiftMode
    assert AVOIDANCE_MODES.get('reactive') is ReactiveMode
    assert AVOIDANCE_MODES.get('off') is OffMode


def test_the_builtins_are_entry_points_too():
    names = sorted(e.name for e in entry_points('dharma.avoidance_modes'))
    assert set(BUILTIN) <= set(names)


def test_what_each_builtin_needs():
    modes = {n: AVOIDANCE_MODES.get(n) for n in BUILTIN}
    needs = {n: (m.needs_strafe, m.needs_avoidance) for n, m in modes.items()}
    assert needs == {
        'path_shift': (True, True),
        'reactive': (False, True),
        'off': (False, False),
    }


def test_an_unknown_mode_is_refused_with_the_registered_ones():
    with pytest.raises(ConfigError) as error:
        build(FollowerConfig, {'avoidance_mode': 'nope'})
    assert "avoidance_mode: 'nope' is not one of" in str(error.value)
    assert str(['', *BUILTIN]) in str(error.value)
    for name in ['', *BUILTIN]:
        assert build(FollowerConfig, {'avoidance_mode': name}).avoidance_mode == name


def test_a_mode_needing_strafe_is_refused_on_a_diff_robot_with_the_usable_ones():
    with pytest.raises(ConfigError, match='use off or reactive'):
        for_robot(FollowerConfig(avoidance_mode='path_shift'), DIFF)


def test_path_shift_shifts_only_with_a_strafing_controller():
    rig = Rig(route_of(straight_route(0.0, 4.0)), FollowerConfig(avoidance_mode='path_shift'))
    mode = rig.follower.tracker.mode
    assert isinstance(mode, PathShiftMode) and rig.follower.tracker.shifting
    stanley = Rig(route_of(straight_route(0.0, 4.0)), controller='stanley').follower.controller
    assert not mode.shifts(stanley)


def test_reactive_applies_the_avoidance_output():
    rig = Rig(route_of(straight_route(0.0, 4.0)), FollowerConfig(avoidance_mode='reactive'))
    tracker = rig.follower.tracker
    scan = rig.scan()
    plain = tracker.step(rig.pose, scan, None, 0.0, 0.05, False, False).command
    tracker.restart(0.0)
    half = AvoidanceOut(velocity_scale=0.5, lateral_bias=0.1)
    bent = tracker.step(rig.pose, scan, half, 0.0, 0.05, False, False).command
    assert bent.vx == pytest.approx(0.5 * plain.vx)
    assert bent.vy == pytest.approx(0.5 * plain.vy + 0.1)


def test_a_third_party_mode_is_loaded_from_its_entry_point(plugged):
    assert plugged.names() == sorted([*BUILTIN, 'creep', 'side', 'tuned'])
    assert plugged.get('creep') is CreepMode
    assert build(FollowerConfig, {'avoidance_mode': 'creep'}).avoidance_mode == 'creep'
    with pytest.raises(ConfigError) as error:
        for_robot(FollowerConfig(avoidance_mode='side'), DIFF)
    assert 'avoidance_mode: side slides sideways' in str(error.value)
    assert 'use creep or off or reactive or tuned' in str(error.value)


def test_the_follower_drives_with_a_third_party_mode(plugged):
    config = FollowerConfig(require_localization=False, avoidance_mode='creep')
    rig = Rig(route_of(straight_route(0.0, 8.0)), config)
    rig.avoidance, rig.avoidance_age = None, float('inf')  # not needed by this mode
    assert rig.follower.start(rig.pose)[0]
    rig.run(3.0)
    assert CreepMode.calls > 0 and rig.pose.x > 0.1
    assert not rig.follower.tracker.shifting
    fast = Rig(route_of(straight_route(0.0, 8.0)), replace(config, avoidance_mode='off'))
    assert fast.follower.start(fast.pose)[0]
    fast.run(3.0)
    assert rig.pose.x < fast.pose.x


def test_a_registered_class_must_be_a_mode():
    with pytest.raises(TypeError):
        AVOIDANCE_MODES.register('bad')(NotAMode)
    assert 'bad' not in AVOIDANCE_MODES


def test_the_builtins_have_no_parameters():
    for name in BUILTIN:
        assert AVOIDANCE_MODES.get(name).Config is NoConfig
        assert entries(AVOIDANCE_MODES.get(name).Config) == []
    assert OffMode(ROBOT).config == NoConfig()


def test_controller_and_avoidance_mode_offer_the_registered_names(plugged):
    specs = {e.name: e.spec for e in entries(FollowerConfig)}
    assert specs['controller'].choices == ('', *CONTROLLERS.names())
    assert specs['avoidance_mode'].choices == ('', *sorted([*BUILTIN, 'creep', 'side', 'tuned']))
    assert (
        specs['avoidance_mode']
        .describe()
        .endswith('("" | creep | off | path_shift | reactive | side | tuned)')
    )


def test_the_follower_passes_the_selected_mode_its_parameters(plugged):
    config = FollowerConfig(require_localization=False, avoidance_mode='tuned')
    route = route_of(straight_route(0.0, 8.0))
    assert Rig(route, config).follower.tracker.mode.config == TunedConfig()
    rig = Rig(route, config, modes={'tuned': TunedConfig(scale=0.25)})
    assert rig.follower.tracker.mode.config.scale == 0.25
    rig.avoidance, rig.avoidance_age = None, float('inf')  # not needed by this mode
    assert rig.follower.start(rig.pose)[0]
    rig.run(1.0)
    s = rig.follower.tracker.progress.s
    rig.follower.set_mode_config('tuned', TunedConfig(scale=0.75))
    assert rig.follower.tracker.mode.config.scale == 0.75
    assert rig.follower.tracker.progress.s == s
    tracker = rig.follower.tracker
    rig.follower.set_mode_config('creep', NoConfig())  # not the selected mode: nothing restarts
    assert rig.follower.tracker is tracker


def test_the_console_lists_each_mode_section_but_not_the_followers_own(plugged):
    follower = next(n for n in nodes()['nodes'] if n['node'] == 'path_follower_node')
    prefixes = {prefix: cls for cls, prefix in follower['configs']}
    assert prefixes['tuned.'] is TunedConfig
    assert 'path_shift.' not in prefixes  # FollowerConfig.path_shift, declared once
