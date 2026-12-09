"""Tags file services load_tags, record_tags, record_tag (never sleeping on the TF executor)."""

from __future__ import annotations

import math
import os
import threading

from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from std_srvs.srv import Trigger

from dharma_interfaces.srv import LoadFile, RecordTag
from dharma_localization.core.tags import load_site_tags
from dharma_utils.io import PathError, resolve_inside, write_tags
from dharma_utils.io.tag_catalog import facing_yaw

RECORD_MARGIN_SEC = 3.0


class TagServices:
    """The active tags file of the node and the services around it."""

    def __init__(self, node, group):
        self.node = node
        self.path = ''
        self.done = threading.Event()
        self.result = (False, '')
        node.create_service(
            LoadFile, 'localization/load_tags', self.srv_load, callback_group=group
        )
        recording = MutuallyExclusiveCallbackGroup()  # one recording at a time
        node.create_service(
            Trigger, 'localization/record_tags', self.srv_record, callback_group=recording
        )
        node.create_service(
            RecordTag, 'localization/record_tag', self.srv_record_tag, callback_group=recording
        )

    def tick(self, now: float):
        """End a finished recording (called by the TF timer)."""
        node = self.node
        with node.lock:
            session = node.localizer.session
            if session is None or not session.done(now):
                return
            self.result = node.localizer.finish_record(self.path)
            node.tag_input.watch()
        node.publish_markers()
        self.done.set()

    def srv_load(self, request, response):
        """Switch the tags file (path inside sites_dir); create starts an empty one."""
        raw = request.path.strip()
        if not raw:
            response.success, response.message = False, 'empty path'
            return response
        try:
            path = resolve_inside(self.node.config.sites_dir, raw)
        except PathError as error:
            response.success, response.message = False, str(error)
            self.node.log.error('load_tags refused', reason=str(error))
            return response
        if request.create and not os.path.exists(path):
            try:
                write_tags(path, {})
            except (OSError, ValueError) as error:
                response.success, response.message = False, f'cannot create {path}: {error}'
                return response
        response.success, response.message = self.load(path)
        return response

    def load(self, path: str) -> tuple[bool, str]:
        """Use path as the tags file (missing: no tags yet; broken entries are reported)."""
        declared, problems = load_site_tags(path)
        for problem in problems:
            self.node.log.error('tags file problem', problem=problem)
        with self.node.lock:
            self.path = path
            self.node.localizer.set_tags(declared)
            self.node.tag_input.watch()
            known = len(self.node.localizer.tags)
        self.node.publish_markers()
        message = f'{known} tag(s) surveyed of {len(declared)} from {path or "(no file)"}'
        if problems:
            message += f'; {len(problems)} problem(s): ' + '; '.join(problems)
        self.node.log.info(
            'tags file', path=path, surveyed=known, tags=len(declared), problems=len(problems)
        )
        return True, message

    def srv_record(self, _request, response):
        """Record the map pose of the visible declared tags over record_duration_sec."""
        timeout = self.node.config.tag.record_duration_sec + RECORD_MARGIN_SEC
        response.success, response.message = self.record('', timeout, 'record_tags refused')
        return response

    def srv_record_tag(self, request, response):
        """Record one declared tag: wait for it in view, then average it (the file read first)."""
        frame, node, cfg = request.frame.strip(), self.node, self.node.config.tag
        if self.path and frame and node.localizer.session is None:
            self.load(self.path)  # a tag declared since the last load_tags is known
        timeout = cfg.record_wait_sec + cfg.record_duration_sec + RECORD_MARGIN_SEC
        ok, message = self.record(frame, timeout, 'record_tag refused') if frame else (
            False, 'record_tag refused: no frame'
        )  # fmt: skip
        with node.lock:
            tag, avg = node.localizer.declared.get(frame), node.localizer.recorded.get(frame)
        if ok and tag is not None and tag.pose is not None and avg is not None:
            response.x, response.y, response.z = (float(v) for v in tag.pose[:3])
            response.yaw = facing_yaw(tag.pose)
            response.samples = avg.samples
            response.std_m, response.std_yaw = avg.std_m, avg.std_yaw
            spread = f'{avg.std_m * 100:.1f} cm, {math.degrees(avg.std_yaw):.1f} deg'
            message = f'{frame} recorded from {avg.samples} detections (spread {spread})'
        response.success, response.message = ok, message
        return response

    def record(self, frame: str, timeout: float, refused: str) -> tuple[bool, str]:
        """Run one recording (frame: that tag alone) and return its (success, message)."""
        node = self.node
        with node.lock:
            self.done.clear()
            reason = node.localizer.start_record(node.now_sec(), frame)
            node.tag_input.watch()  # a recording polls the tags, surveyed or not
        if reason:
            node.log.error(f'{refused}: {reason}')
            return False, f'{refused}: {reason}'
        if not self.done.wait(timeout):
            with node.lock:
                node.localizer.session = None
                node.tag_input.watch()
            return False, 'recording did not finish (TF stalled?)'
        ok, message = self.result
        (node.log.info if ok else node.log.error)(message)
        return ok, message
