"""scripts/brake_test.py: the braking figures of step-to-zero runs with known values."""

from __future__ import annotations

import importlib.util
import math
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
TOOL = ROOT / 'scripts' / 'brake_test.py'
SPEC = importlib.util.spec_from_file_location('brake_test', TOOL)
brake = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = brake  # dataclasses resolve string annotations through sys.modules
SPEC.loader.exec_module(brake)

STEP = 4.0  # s: the command goes to zero


def run(v0=0.5, decel=0.6, reaction=0.2, rate=50.0, step=STEP, sign=1.0, marker=False):
    """Rows of a body that keeps v0 for the reaction time after the step, then brakes evenly."""
    rows = []
    for i in range(int(7.0 * rate)):
        t = i / rate
        cmd = v0 if 1.0 <= t < step else 0.0
        v = v0 if t >= 1.0 else 0.0
        if t >= step + reaction:
            v = max(0.0, v0 - decel * (t - step - reaction))
        rows.append((t, sign * cmd, sign * v))
    if marker:  # what drive records: the exact time of the command change, no measurement
        rows.append((step, 0.0, math.nan))
        rows.sort(key=lambda row: row[0])
    return rows


def figures(rows):
    t, cmd, v = (np.array(column, dtype=float) for column in zip(*rows))
    return brake.analyze(t, cmd, v)


@pytest.mark.parametrize(
    ('v0', 'decel', 'reaction'), [(0.5, 0.6, 0.2), (1.2, 1.5, 0.08), (0.3, 0.4, 0.0)]
)
def test_the_reaction_time_and_the_deceleration_of_a_known_run_come_back(v0, decel, reaction):
    b = figures(run(v0, decel, reaction))
    assert b.v0 == pytest.approx(v0)
    assert b.decel == pytest.approx(decel, abs=1e-6)
    assert b.reaction_sec == pytest.approx(reaction, abs=1e-6)
    model = v0 * reaction + v0 * v0 / (2.0 * decel)
    assert b.model_distance == pytest.approx(model, abs=1e-6)
    assert b.distance == pytest.approx(model, abs=0.005)  # the samples do not hit the stop


def test_a_yaw_run_and_a_run_backwards_give_the_same_figures():
    forward, backward = figures(run()), figures(run(sign=-1.0))
    assert backward.decel == pytest.approx(forward.decel)
    assert backward.reaction_sec == pytest.approx(forward.reaction_sec)
    assert backward.distance == pytest.approx(forward.distance)


def test_the_reaction_counts_from_the_recorded_time_of_the_command_change():
    """Odometry at 20 Hz: the step falls between two samples, the marker row has its time."""
    step = 4.013
    with_marker = figures(run(rate=20.0, step=step, marker=True))
    assert with_marker.reaction_sec == pytest.approx(0.2, abs=1e-6)
    without = figures(run(rate=20.0, step=step))
    assert without.reaction_sec < 0.2 - 0.03  # counted from the next sample: too short


def test_a_run_written_and_read_back_keeps_its_figures(tmp_path):
    rows = run(marker=True)
    brake.write_run(tmp_path / 'run.csv', rows)
    t, cmd, v = brake.read_run(tmp_path / 'run.csv')
    assert len(t) == len(rows)
    assert np.isnan(v).sum() == 1
    b = brake.analyze(t, cmd, v)
    assert b.decel == pytest.approx(0.6, abs=1e-3)
    assert b.reaction_sec == pytest.approx(0.2, abs=1e-3)


def test_a_run_that_cannot_be_analysed_says_why():
    moving = [(t, 0.5, v) for t, _, v in run()]
    with pytest.raises(ValueError, match='no step'):
        figures(moving)
    coasting = [(t, cmd, 0.5 if t >= 1.0 else 0.0) for t, cmd, _ in run()]
    with pytest.raises(ValueError, match='too few samples while braking'):
        figures(coasting)


def test_the_report_gives_the_worst_values_to_configure(tmp_path, capsys):
    brake.write_run(tmp_path / 'a.csv', run(decel=0.6, reaction=0.1))
    brake.write_run(tmp_path / 'b.csv', run(decel=0.8, reaction=0.3))
    paths = [tmp_path / 'a.csv', tmp_path / 'b.csv', tmp_path / 'missing.csv']
    assert brake.report(paths) == 0
    out = capsys.readouterr().out
    assert 'worst of 2 runs: reaction 0.300 s, deceleration 0.600' in out
    assert 'missing.csv' in out
    assert 'skipped' in out
    assert brake.report([tmp_path / 'missing.csv']) == 1


def test_the_command_goes_to_the_axis_that_is_measured():
    msg = SimpleNamespace(linear=SimpleNamespace(x=0.0), angular=SimpleNamespace(z=0.0))
    assert brake.twist(msg, 0.5, angular=False).linear.x == 0.5
    assert msg.angular.z == 0.0
    assert brake.twist(msg, 1.0, angular=True).angular.z == 1.0


def tool(*args: str, cwd: Path) -> subprocess.CompletedProcess:
    return subprocess.run(
        [sys.executable, str(TOOL), *args],
        cwd=cwd,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        check=False,
    )


def test_the_command_line_analyses_runs_without_ros(tmp_path):
    brake.write_run(tmp_path / 'lin_0.5_1.csv', run())
    done = tool('analyze', 'lin_0.5_1.csv', cwd=tmp_path)
    assert done.returncode == 0, done.stdout
    assert 'worst of 1 runs: reaction 0.200 s, deceleration 0.600' in done.stdout
    assert tool('analyze', 'missing.csv', cwd=tmp_path).returncode == 1


@pytest.mark.parametrize('speed', ['0', 'nan', 'inf'])
def test_a_drive_without_a_usable_speed_is_refused_before_ros_starts(tmp_path, speed):
    done = tool('drive', '--speed', speed, '--out', 'run.csv', cwd=tmp_path)
    assert done.returncode == 2, done.stdout
    assert '--speed must be a finite, non-zero value' in done.stdout
    assert not (tmp_path / 'run.csv').exists()


def stack_checkouts() -> bool:
    """Put dharma_utils and dharma_sim of src/dharma on sys.path; False when one is missing."""
    for package in ('dharma_utils', 'dharma_sim'):
        found = [
            p for p in (ROOT / 'src' / 'dharma').glob(f'*/{package}') if (p / package).is_dir()
        ]
        if not found:
            return False
        if str(found[0]) not in sys.path:
            sys.path.insert(0, str(found[0]))
    return True


def test_the_demo_run_of_the_simulator_body_has_the_values_it_was_given(tmp_path):
    if not stack_checkouts():
        pytest.skip('needs the dharma_utils and dharma_sim checkouts in src/dharma')
    brake.demo(tmp_path / 'demo.csv', speed=0.5, decel=0.6, latency=0.12, noise=0.01, seed=0)
    b = brake.analyze(*brake.read_run(tmp_path / 'demo.csv'))
    assert b.v0 == pytest.approx(0.5, abs=0.01)
    assert b.decel == pytest.approx(0.6, abs=0.05)
    assert b.reaction_sec == pytest.approx(0.12, abs=0.04)
    assert b.distance == pytest.approx(b.model_distance, abs=0.02)


@pytest.mark.parametrize(
    'page',
    [
        'README.md',
        'docs/README.md',
        'docs/guide/Robot-Profile.md',
        'docs/manual/chapters/configuration.tex',
    ],
)
def test_the_documentation_names_the_tool_where_it_is(page):
    text = (ROOT / page).read_text(encoding='utf-8')
    assert 'scripts/brake_test.py' in text
    assert 'manual/tools/brake_test.py' not in text


def test_the_ci_job_that_runs_this_file_installs_numpy():
    workflow = yaml.safe_load((ROOT / '.github/workflows/ci.yml').read_text(encoding='utf-8'))
    runs = [step.get('run', '') for step in workflow['jobs']['scripts']['steps']]
    assert any('scripts/test' in run for run in runs)
    installed = [word for run in runs if run.startswith('pip install') for word in run.split()]
    assert 'numpy' in installed
