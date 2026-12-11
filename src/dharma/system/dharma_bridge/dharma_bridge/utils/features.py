"""features: make_room, retreat and the side camera, read, set and kept from the app."""

from __future__ import annotations

import os
import time

from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters, SetParametersAtomically
import yaml

from dharma_bridge.core import features as core
from dharma_bridge.utils.field_size import read_tuning, section_of, write_tuning
from dharma_utils.ros.convert import parameter_number

SIDE_CAMERA_NODE = 'side_camera'  # its node name, in any namespace (outside the stack)
SIDE_CAMERA_STATUS = '/side_camera/status'  # a publisher here: the side camera is there too
PROBE_SEC = 5.0  # the follower's parameters are looked up this often, for the welcome
TICK_SEC = 1.0
FOLLOWER = 'follower'  # the call key of the follower's set (make_room and retreat at once)
NOT_READY = object()  # a call that could not start: its service is not available


def plain(value: ParameterValue):
    """Return a parameter value as bool or float, None for any other type."""
    if value.type == ParameterType.PARAMETER_BOOL:
        return bool(value.bool_value)
    return parameter_number(value)


def read_request(feature: str) -> GetParameters.Request:
    """Return the request that reads a feature's parameters."""
    names = [core.parameter_name(feature, k) for k in core.KEYS[feature]]
    return GetParameters.Request(names=names)


def parameters(feature: str, values: dict) -> list:
    """Return the Parameter messages of a feature's keys (bool, else double)."""
    out = []
    for key, value in values.items():
        if isinstance(value, bool):
            msg = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=value)
        else:
            msg = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(value))
        out.append(Parameter(name=core.parameter_name(feature, key), value=msg))
    return out


def set_reason(service: str, response) -> str | None:
    """Return why a set failed (no answer, refused), None when every parameter was set."""
    if response is NOT_READY:
        return f'{service} is not available'
    if response is None:
        return f'{service} did not answer'
    results = [response.result] if hasattr(response, 'result') else list(response.results)
    for result in results:
        if not result.successful:
            return result.reason or f'refused by {service.rsplit("/", 1)[0]}'
    return None if results else f'{service} set nothing'


class Features:
    """features: read the features, set some (kept in the tuning file), or reset them."""

    def __init__(self, node, commands, inputs, clients, cfg):
        # cfg: the bridge's commands section (follower_node, tuning_file, call_timeout_sec)
        self._node, self._commands, self._inputs, self._clients = node, commands, inputs, clients
        self.log, self.timeout = node.log, cfg.call_timeout_sec
        self.follower = cfg.follower_node
        self.tuning_file = os.path.expanduser(cfg.tuning_file)
        self.sections = {
            core.MAKE_ROOM: section_of(cfg.follower_node),
            core.RETREAT: section_of(cfg.follower_node),
            core.SIDE_CAMERA: section_of(SIDE_CAMERA_NODE),
        }
        self.present = dict.fromkeys(core.ORDER, False)  # the last lookup, for the welcome
        self._probe_calls: dict = {}
        self._probe_due = 0.0
        node.every(TICK_SEC, self._probe, steady=True)

    def handlers(self) -> dict:
        """Return the features handler (the welcome lists it only while one is available)."""
        return {core.FEATURES: self._run}

    def hidden(self) -> tuple:
        """Return ('features',) for the welcome while no feature is available, else ()."""
        return () if any(self.present.values()) else (core.FEATURES,)

    def side_camera_node(self) -> str:
        """Return the side camera node's full name, '' while it is not running."""
        for name, namespace in self._node.get_node_names_and_namespaces():
            if name == SIDE_CAMERA_NODE:
                return f'{namespace.rstrip("/")}/{name}'
        return ''

    def node_of(self, feature: str) -> str:
        """Return the node of a feature's parameters ('' for a side camera not running)."""
        return self.side_camera_node() if feature == core.SIDE_CAMERA else self.follower

    def read_calls(self, now: float, features=core.FOLLOWER) -> dict:
        """Start the reads of the features: feature -> Call, or NOT_READY."""
        calls = {}
        for feature in features:
            node = self.node_of(feature)
            call = None
            if node:
                name, request = f'{node}/get_parameters', read_request(feature)
                call = self._clients.call(GetParameters, name, request, self.timeout, now)
            calls[feature] = NOT_READY if call is None else call
        return calls

    def _probe(self):
        """Look the follower's features up every PROBE_SEC, the side camera by node or status."""
        now = time.monotonic()
        if not self._probe_calls and now >= self._probe_due:
            self._probe_due = now + PROBE_SEC
            self._probe_calls = self.read_calls(now)
        answers = polled(self._probe_calls, now) if self._probe_calls else None
        if answers is None:
            return
        self._probe_calls = {}
        found = {f: core.feature_values(f, values(answers[f])) for f in core.FOLLOWER}
        side = bool(self.side_camera_node()) or self._node.count_publishers(SIDE_CAMERA_STATUS) > 0
        self.present = {**{f: v is not None for f, v in found.items()}, core.SIDE_CAMERA: side}

    def keep(self, entries: dict) -> str | None:
        """Write the entries ({section: {name: value or None}}) to the tuning file; why not."""
        try:
            data = read_tuning(self.tuning_file)
            for section, named in entries.items():
                data = core.tuned(data, section, named)
            write_tuning(self.tuning_file, data)
        except (OSError, ValueError, yaml.YAMLError) as error:
            self.log.error('features not saved', file=self.tuning_file, error=str(error))
            return str(error)
        return None

    def _run(self, command, now: float):
        args = dict(command.args or {})
        nav = self._inputs.nav
        refusal = core.features_refusal(args)
        if refusal is None:
            refusal = core.driving_refusal(core.wanted(args), nav.state if nav else None)
        if refusal is not None:
            self._commands.finish(command.id, False, refusal)
            return
        job = Job(self, command.id, args, now)
        self._commands.running(command.id, job, Job.poll)

    def finish(self, cid: int, ok: bool, message: str, data=None):
        """Answer the command."""
        self._commands.finish(cid, ok, message, data)

    def set_calls(self, change: dict, side_node: str, now: float) -> dict:
        """Start the sets of a change: key -> (service, call or NOT_READY)."""
        wanted = {}
        follower = [p for f in core.FOLLOWER if f in change for p in parameters(f, change[f])]
        if follower:
            request = SetParametersAtomically.Request(parameters=follower)
            name = f'{self.follower}/set_parameters_atomically'
            wanted[FOLLOWER] = (SetParametersAtomically, name, request)
        if core.SIDE_CAMERA in change:
            side = parameters(core.SIDE_CAMERA, change[core.SIDE_CAMERA])
            request = SetParameters.Request(parameters=side)
            wanted[core.SIDE_CAMERA] = (SetParameters, f'{side_node}/set_parameters', request)
        calls = {}
        for key, (kind, name, request) in wanted.items():
            call = self._clients.call(kind, name, request, self.timeout, now)
            calls[key] = (name, NOT_READY if call is None else call)
        return calls


def values(response) -> list | None:
    """Return the plain values of a GetParameters answer (None: no answer)."""
    if response is None or response is NOT_READY:
        return None
    return [plain(v) for v in response.values]


def polled(calls: dict, now: float) -> dict | None:
    """Return {key: response, None or NOT_READY} once every call has finished, else None."""
    out = {}
    for key, call in calls.items():
        if call is NOT_READY:
            out[key] = NOT_READY
            continue
        finished, response = call.poll(now)
        if not finished:
            return None
        out[key] = response
    return out


class Job:
    """One features command: read every feature, set the change, keep it, answer once."""

    def __init__(self, features: Features, cid: int, args: dict, now: float):
        self.features, self.cid = features, cid
        self.reset = bool(args.pop(core.RESET, False))
        self.change = core.wanted(args)
        self.side_node = features.side_camera_node()
        self.reads = features.read_calls(now, core.ORDER)
        self.sets: dict = {}  # key -> (service, call), once the reads are in
        self.found: dict = {}

    def poll(self, now: float) -> bool:
        """Advance; return True once the command is answered."""
        if self.reads:
            answers = polled(self.reads, now)
            if answers is None:
                return False
            self.reads = {}
            return self._read(answers, now)
        answers = polled({k: c for k, (_, c) in self.sets.items()}, now)
        if answers is None:
            return False
        return self._set(answers)

    def _read(self, answers: dict, now: float) -> bool:
        features = self.features
        self.found = {f: core.feature_values(f, values(answers[f])) for f in core.ORDER}
        features.present = {f: v is not None for f, v in self.found.items()}
        refusal = core.unavailable_refusal(self.change, self.found)
        if refusal is not None:
            features.finish(self.cid, False, refusal)
            return True
        data = core.answer_data(self.found)
        if self.reset:
            entries: dict = {}
            for feature, section in features.sections.items():
                entries.setdefault(section, {}).update(core.forgotten((feature,)))
            failed = features.keep(entries)
            data['saved'] = failed is None
            if failed is not None:
                features.finish(self.cid, True, f'saved features not removed: {failed}', data)
                return True
            features.log.warning('features reset', file=features.tuning_file)
            message = "saved features removed: the robot profile's apply after Dharma restarts"
            features.finish(self.cid, True, message, data)
            return True
        if not self.change:
            features.finish(self.cid, True, 'features', data)
            return True
        self.sets = features.set_calls(self.change, self.side_node, now)
        return self.poll(now)

    def _set(self, answers: dict) -> bool:
        features, reasons, done = self.features, [], []
        for key, (service, _) in self.sets.items():
            reason = set_reason(service, answers[key])
            names = core.FOLLOWER if key == FOLLOWER else (core.SIDE_CAMERA,)
            if reason is None:
                done.extend(f for f in names if f in self.change)
            else:
                reasons.append(reason)
        self.found = core.applied(self.found, self.change, done)
        entries: dict = {}
        for feature in done:
            named = core.kept_values(feature, self.found[feature])
            entries.setdefault(features.sections[feature], {}).update(named)
        failed = features.keep(entries) if entries else None
        if done:
            changed = {f: self.change[f] for f in done}
            features.log.warning('features set from the app', id=self.cid, **flat(changed))
        if reasons:  # what was set stays set (and kept): the app reads them again
            features.finish(self.cid, False, '; '.join(reasons))
            return True
        data = core.answer_data(self.found)
        data['saved'] = failed is None
        message = 'features set and saved'
        if failed is not None:
            message = f'features set, not saved: {failed}'
        features.finish(self.cid, True, message, data)
        return True


def flat(change: dict) -> dict:
    """Return a change as <feature>.<key> -> value (for the log)."""
    return {f'{f}.{k}': v for f, keys in change.items() for k, v in keys.items()}
