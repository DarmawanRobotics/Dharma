from __future__ import annotations

from common import stack


def test_roots_search_the_layer_folders_before_the_flat_checkout(tmp_path, monkeypatch):
    for layer in ('core', 'tools'):
        (tmp_path / 'src' / 'dharma' / layer).mkdir(parents=True)
    monkeypatch.setattr(stack, 'HUB', tmp_path)
    monkeypatch.delenv('DHARMA_SRC', raising=False)
    dharma = tmp_path / 'src' / 'dharma'
    assert stack.roots() == [dharma / 'core', dharma / 'tools', dharma, tmp_path.parent]


def test_dharma_src_comes_first(tmp_path, monkeypatch):
    monkeypatch.setattr(stack, 'HUB', tmp_path)
    monkeypatch.setenv('DHARMA_SRC', str(tmp_path / 'elsewhere'))
    assert stack.roots()[0] == tmp_path / 'elsewhere'
