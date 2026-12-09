"""The robot's tuning file: over the folder's stack.yaml, under params_file, always announced."""

from __future__ import annotations

from pathlib import Path

import yaml

from dharma_bringup import launch_utils, tuning

MUX = '/**/control_mux_node'


def write(path: Path, data) -> str:
    path.write_text(yaml.safe_dump(data) if not isinstance(data, str) else data)
    return str(path)


def sizes(margin: float) -> dict:
    return {MUX: {'ros__parameters': {'field': {'margin': margin}}}}


def test_order_and_announcement(tmp_path, monkeypatch):
    (tmp_path / 'cfg').mkdir()
    write(tmp_path / 'cfg' / 'robot.yaml', {})
    write(tmp_path / 'cfg' / 'stack.yaml', sizes(0.15))
    tuned = write(tmp_path / 'tuning.yaml', sizes(0.07))
    monkeypatch.setenv(tuning.TUNING_ENV, tuned)
    path, notes = tuning.tuning_file(sim=False)
    assert path == tuned
    assert notes == [f'tuning {tuned}: control_mux_node field.margin = 0.07']
    arguments = {'params_file': ''}
    config = str(tmp_path / 'cfg')
    files, merged = launch_utils.merged_files(arguments.get, config, False, '', None, path)
    assert files[-2:] == [tuned, '']
    assert merged['control_mux_node']['ros__parameters']['field']['margin'] == 0.07
    arguments['params_file'] = write(tmp_path / 'explicit.yaml', sizes(0.2))  # still wins
    _, merged = launch_utils.merged_files(arguments.get, config, False, '', None, path)
    assert merged['control_mux_node']['ros__parameters']['field']['margin'] == 0.2


def test_none_in_the_simulator_or_without_a_file(tmp_path, monkeypatch):
    monkeypatch.setenv(tuning.TUNING_ENV, write(tmp_path / 't.yaml', sizes(0.07)))
    assert tuning.tuning_file(sim=True) == ('', [])
    monkeypatch.setenv(tuning.TUNING_ENV, str(tmp_path / 'missing.yaml'))
    assert tuning.tuning_file(sim=False) == ('', [])
    monkeypatch.setenv(tuning.TUNING_ENV, '')
    assert tuning.tuning_file(sim=False) == ('', [])


def test_a_broken_file_is_skipped_with_a_warning(tmp_path, monkeypatch):
    monkeypatch.setenv(tuning.TUNING_ENV, write(tmp_path / 't.yaml', 'a: [unclosed\n'))
    path, notes = tuning.tuning_file(sim=False)
    assert path == ''
    assert len(notes) == 1 and notes[0].startswith('tuning file ignored:')
