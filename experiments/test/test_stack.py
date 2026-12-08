from __future__ import annotations

from common import stack


def test_roots_are_the_layer_folders_of_the_stack(tmp_path, monkeypatch):
    for layer in ('core', 'tools'):
        (tmp_path / 'src' / 'dharma' / layer).mkdir(parents=True)
    monkeypatch.setattr(stack, 'HUB', tmp_path)
    monkeypatch.delenv('DHARMA_SRC', raising=False)
    dharma = tmp_path / 'src' / 'dharma'
    assert stack.roots() == [dharma / 'core', dharma / 'tools']


def test_dharma_src_comes_first(tmp_path, monkeypatch):
    monkeypatch.setattr(stack, 'HUB', tmp_path)
    monkeypatch.setenv('DHARMA_SRC', str(tmp_path / 'elsewhere'))
    assert stack.roots()[0] == tmp_path / 'elsewhere'
