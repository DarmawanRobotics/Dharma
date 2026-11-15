"""A demo node provider, parameter files and a session built from them."""

from __future__ import annotations

from dataclasses import dataclass
import textwrap

from dharma_utils.config import nested, param


@dataclass(frozen=True)
class Shift:
    """Path shift settings."""

    clearance: float = param(0.1, min=0.0, max=2.0, unit='m', doc='gap kept beside the body')
    centre_room: float = param(0.25, min=0.0, max=2.0, unit='m', doc='lane driven in its middle')

    def validate(self) -> list[str]:
        """Return the cross-field problems."""
        return [] if self.centre_room >= self.clearance else ['centre_room below clearance']


@dataclass(frozen=True)
class DemoConfig:
    """A node configuration with every kind of value."""

    enabled: bool = param(True, doc='switch the demo on')
    mode: str = param('path_shift', choices=('path_shift', 'vfh'), doc='avoidance policy')
    rate_hz: float = param(10.0, min=1.0, max=50.0, unit='Hz', doc='loop rate', live=False)
    count: int = param(3, min=0, max=10, doc='how many')
    names: tuple[str, ...] = param(('a',), doc='names')
    path_shift: Shift = nested(Shift)


class FakeEntry:
    """An entry point whose load() returns a provider function."""

    def __init__(self, name: str, provider):
        self.name = name
        self.provider = provider

    def load(self):
        """Return the provider."""
        return self.provider


def provider() -> dict:
    """Return the demo package's console data."""
    return {
        'package': 'demo_pkg',
        'defaults': ['config/demo.yaml'],
        'nodes': [
            {'node': 'demo_node', 'section': 'Navigation', 'configs': [(DemoConfig, '')]},
            {'node': 'other_node', 'section': 'Perception', 'configs': []},
        ],
    }


PACKAGE_DEFAULTS = """\
demo_node:
  ros__parameters:
    count: 4
"""

STACK = """\
/**:
  ros__parameters:
    robot:
      base_height: 0.35
demo_node:
  ros__parameters:
    path_shift:
      clearance: 0.05 # m kept beside the body
"""

SITE = """\
# the site file
demo_node:
  ros__parameters:
    rate_hz: 20.0 # faster here
    hooks.sit: [""]

fastlio_mapping_node:
  ros__parameters:
    mapping:
      extrinsic_est_en: false
"""

EXAMPLE = """\
# /etc/demo/demo.env, read by the service
ROBOT_ID=robot-01
# Extras, off by default
PEOPLE=false
INSPECTION=false
# Where the sites live
SITES_DIR=/home/robot/sites
"""

ENV = 'ROBOT_ID=demo-7\nPEOPLE=true\n'


def write_files(tmp_path) -> dict:
    """Write the demo files; return their paths."""
    share = tmp_path / 'share' / 'demo_pkg'
    (share / 'config').mkdir(parents=True)
    (share / 'config' / 'demo.yaml').write_text(PACKAGE_DEFAULTS)
    files = {'share': str(share)}
    for name, text in (('stack', STACK), ('site', SITE), ('example', EXAMPLE), ('env', ENV)):
        path = tmp_path / f'{name}.txt'
        path.write_text(textwrap.dedent(text))
        files[name] = str(path)
    return files
