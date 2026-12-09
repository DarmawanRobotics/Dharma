"""The tags file services: record_tag reads the file again only while it is the active one."""

from __future__ import annotations

import json
import threading
from types import SimpleNamespace

from dharma_localization.utils import tag_services
from dharma_localization.utils.tag_services import TagServices


class FakeLocalizer:
    """set_tags only, as TagServices.load uses it."""

    def __init__(self):
        self.declared, self.tags = {}, {}

    def set_tags(self, declared):
        self.declared = dict(declared)
        self.tags = {f: t for f, t in declared.items() if t.pose}


def node():
    log = SimpleNamespace(info=lambda *a, **k: None, error=lambda *a, **k: None)
    return SimpleNamespace(
        lock=threading.RLock(),
        localizer=FakeLocalizer(),
        tag_input=SimpleNamespace(watch=lambda: None),
        log=log,
        publish_markers=lambda: None,
        create_service=lambda *a, **k: None,
    )


def test_reading_again_never_switches_back_to_the_previous_sites_file(tmp_path, monkeypatch):
    old, new = tmp_path / 'old.json', tmp_path / 'new.json'
    old.write_text(json.dumps({'tag36h11:5': {'id': 5}}))
    new.write_text(json.dumps({'tag36h11:9': {'id': 9}}))
    services = TagServices(node(), group=None)
    assert services.load(str(old))[0]
    read = tag_services.load_site_tags

    def slow_read(path):  # load_tags of the new site lands while record_tag reads the old file
        out = read(path)
        if path == str(old):
            services.load(str(new))
        return out

    monkeypatch.setattr(tag_services, 'load_site_tags', slow_read)
    assert services.load(str(old), again=True) == (False, f'the tags file changed to {new}')
    assert services.path == str(new) and set(services.node.localizer.declared) == {'tag36h11:9'}
