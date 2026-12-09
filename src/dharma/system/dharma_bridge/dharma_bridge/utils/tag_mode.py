"""tag_localization: tags localize the robot whenever seen (auto) or only on localize (manual)."""

# Manual is localization's tag.auto_localize and tag.auto_correct both off: a tag in view changes
# nothing until the app sends localize (localization/start, the most precise tag in view, once).
# Auto is both on. The mode is kept in the robot's tuning file, like field_size, so it holds
# after a restart.

from __future__ import annotations

import os

from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
import yaml

from dharma_bridge.utils.clients import Step
from dharma_bridge.utils.field_size import read_tuning, section_of, write_tuning

TAG_MODE = 'tag_localization'
MODES = ('auto', 'manual')
LOCALIZATION_NODE = 'localization_node'
PARAMS = ('auto_localize', 'auto_correct')  # tag.<name> of localization
USAGE = 'tag_localization takes {"mode": "auto"} or {"mode": "manual"}, or nothing: the mode'


def mode_refusal(args: dict) -> str | None:
    """Return why tag_localization args are refused, or None ({} reads the mode)."""
    if not args:
        return None
    if set(args) != {'mode'}:
        return USAGE
    if args['mode'] not in MODES:
        return "tag_localization mode must be 'auto' or 'manual'"
    return None


def read_request() -> GetParameters.Request:
    """Return the request that reads the two switches."""
    return GetParameters.Request(names=[f'tag.{n}' for n in PARAMS])


def read_mode(response) -> str | None:
    """Return auto, manual or mixed (set apart by hand) from a GetParameters answer, or None."""
    values = list(response.values)
    if len(values) != len(PARAMS) or any(v.type != ParameterType.PARAMETER_BOOL for v in values):
        return None
    flags = {bool(v.bool_value) for v in values}
    if flags == {True}:
        return 'auto'
    return 'manual' if flags == {False} else 'mixed'


def set_request(mode: str) -> SetParameters.Request:
    """Return the request that sets both switches for the mode."""
    value = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=mode == 'auto')
    return SetParameters.Request(
        parameters=[Parameter(name=f'tag.{n}', value=value) for n in PARAMS]
    )


def set_judged(response) -> tuple:
    """Return (ok, message) of a SetParameters answer."""
    results = list(response.results)
    for result in results:
        if not result.successful:
            return False, result.reason or 'refused by localization'
    return bool(results), 'tag localization set'


def tuned(data: dict, section: str, mode: str) -> dict:
    """Return data with the tag switches of section set for the mode, the rest kept."""
    out = dict(data)
    node = dict(out.get(section) or {})
    values = dict(node.get('ros__parameters') or {})
    for name in PARAMS:
        values.pop(f'tag.{name}', None)  # one spelling only: nested
    tag = {k: v for k, v in dict(values.get('tag') or {}).items() if k not in PARAMS}
    tag.update(dict.fromkeys(PARAMS, mode == 'auto'))
    values['tag'] = tag
    out[section] = {**node, 'ros__parameters': values}
    return out


def mode_message(mode: str) -> str:
    """Return what the mode means, for the answer."""
    if mode == 'auto':
        return 'tag localization auto: a tag in view localizes and corrects the robot'
    if mode == 'manual':
        return 'tag localization manual: tags localize the robot only on localize'
    return 'tag localization mixed: tag.auto_localize and tag.auto_correct differ'


class TagMode:
    """tag_localization: read the mode, or set it (kept in the tuning file)."""

    def __init__(self, commands, log, cfg):
        # cfg: the bridge's commands section (tuning_file)
        self._commands, self._log = commands, log
        self.get_service = f'{LOCALIZATION_NODE}/get_parameters'
        self.set_service = f'{LOCALIZATION_NODE}/set_parameters'
        self.tuning_file = cfg.tuning_file
        self.section = section_of(LOCALIZATION_NODE)

    def handlers(self) -> dict:
        """Return the tag_localization handler."""
        return {TAG_MODE: self._run}

    def keep(self, mode: str) -> str | None:
        """Write the mode into the tuning file; return why it failed or None."""
        path = os.path.expanduser(self.tuning_file)
        try:
            write_tuning(path, tuned(read_tuning(path), self.section, mode))
        except (OSError, ValueError, yaml.YAMLError) as error:
            self._log.error('tag localization mode not saved', file=path, error=str(error))
            return str(error)
        return None

    def _run(self, command, now: float):
        args = dict(command.args or {})
        refusal = mode_refusal(args)
        if refusal is not None:
            self._commands.finish(command.id, False, refusal)
            return
        data: dict = {}  # the answer: the mode in use after this command

        def read(response) -> tuple:
            mode = read_mode(response)
            if mode is None:
                return False, f'{LOCALIZATION_NODE} has no tag.auto_localize, tag.auto_correct'
            data['mode'] = mode
            return True, mode_message(mode)

        def kept(response) -> tuple:
            ok, message = set_judged(response)
            if not ok:
                return ok, message
            mode = args['mode']
            data['mode'] = mode
            failed = self.keep(mode)
            data['saved'] = failed is None
            self._log.warning('tag localization set from the app', id=command.id, mode=mode)
            if failed is not None:
                return True, f'{mode_message(mode)} (not saved: {failed})'
            return True, mode_message(mode)

        if args:
            steps = [Step(SetParameters, self.set_service, set_request(args['mode']), judge=kept)]
        else:
            steps = [Step(GetParameters, self.get_service, read_request(), judge=read)]
        self._commands.chain(command.id, steps, now, data)
