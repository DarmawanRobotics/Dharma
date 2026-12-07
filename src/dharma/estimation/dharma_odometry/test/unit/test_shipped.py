"""What the package ships: a preset for every estimator, no trace of the dropped Leg-KILO."""

from __future__ import annotations

from pathlib import Path
import re

from dharma_odometry import methods as registry

ROOT = Path(__file__).resolve().parents[2]


def shipped_methods() -> dict:
    """Return the methods this package registers, read from the source tree."""
    entry = (ROOT / 'resource' / 'methods' / 'dharma_odometry').read_text()
    lines = registry.resource_lines(entry)
    return registry.load([('dharma_odometry', str(ROOT), line) for line in lines])


def methods_without_preset(methods: dict) -> set:
    return {m.name for m in methods.values() if m.estimator is not None and not m.preset}


def test_every_estimator_the_launch_offers_has_a_preset():
    """Without a preset an estimator starts with empty topics: each one ships its preset."""
    methods = shipped_methods()
    assert [m for m in methods.values() if m.estimator], 'the package ships no estimator'
    assert methods_without_preset(methods) == set()


def test_an_estimator_without_a_preset_is_caught():
    """The guard above can fail: a method that starts a node but has no preset is reported."""
    methods = shipped_methods()
    bare = registry.Method(
        'no_such_estimator', '', '', '', estimator=methods['fast_lio'].estimator
    )
    assert methods_without_preset({**methods, bare.name: bare}) == {'no_such_estimator'}


LEG_KILO = re.compile(r'leg[-_ ]?kilo', re.IGNORECASE)
# files a user reads or the build uses; the CHANGELOG keeps the history, the launch names it
# only to refuse it (test_launch.py)
SHIPPED = ('README.md', 'docs', 'config', 'package.xml', 'setup.py', '.github')


def test_nothing_shipped_names_leg_kilo():
    files = [ROOT / name for name in SHIPPED]
    files = [f for top in files for f in ([top] if top.is_file() else top.rglob('*'))]
    files = [f for f in files if '__pycache__' not in f.parts]
    named = [
        str(f.relative_to(ROOT))
        for f in files
        if f.is_file() and LEG_KILO.search(f.read_text(errors='replace'))
    ]
    assert not named, f'Leg-KILO is dropped but named in {named}'
