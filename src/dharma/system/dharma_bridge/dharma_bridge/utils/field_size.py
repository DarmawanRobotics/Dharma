"""field_size: the protective field's sizes in the control mux, kept in the robot's tuning file."""

from __future__ import annotations

import math
import os
import tempfile

from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
import yaml

from dharma_bridge.utils.clients import Step

FIELD_SIZE = 'field_size'
SIZES = ('margin', 'remote_margin', 'lateral_margin', 'yaw_margin')  # field.<name> of the mux
LIMITS = {'margin': 2.0, 'remote_margin': 2.0, 'lateral_margin': 1.0, 'yaw_margin': 1.0}
RESET = 'reset'  # {"reset": true}: the tuning file forgets the sizes (the profile's after restart)


def size_refusal(args: dict) -> str | None:
    """Return why field_size args are refused, or None: known names, numbers in range."""
    if RESET in args:
        return None if args == {RESET: True} else 'field_size reset is {"reset": true} alone'
    unknown = sorted(set(args) - set(SIZES))
    if unknown:
        return f'field_size knows {", ".join(SIZES)}, not {", ".join(unknown)}'
    for name, value in args.items():
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            return f'field_size {name} must be a number'
        if not math.isfinite(value) or not 0.0 <= value <= LIMITS[name]:
            return f'field_size {name} must be 0..{LIMITS[name]}'
    return None


def read_request() -> GetParameters.Request:
    """Return the request that reads the four sizes."""
    return GetParameters.Request(names=[f'field.{n}' for n in SIZES])


def read_values(response) -> dict | None:
    """Return the sizes of a GetParameters answer; None when one is not a double."""
    values = list(response.values)
    if len(values) != len(SIZES) or any(v.type != ParameterType.PARAMETER_DOUBLE for v in values):
        return None
    return {n: float(v.double_value) for n, v in zip(SIZES, values)}


def set_request(sizes: dict) -> SetParameters.Request:
    """Return the request that sets the given sizes (name -> value)."""
    params = []
    for name, value in sizes.items():
        val = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(value))
        params.append(Parameter(name=f'field.{name}', value=val))
    return SetParameters.Request(parameters=params)


def set_judged(response) -> tuple:
    """Return (ok, message) of a SetParameters answer: all set, or the mux's first reason."""
    results = list(response.results)
    for result in results:
        if not result.successful:
            return False, result.reason or 'refused by the control mux'
    return bool(results), 'protective field size set'


def section_of(mux_node: str) -> str:
    """Return the tuning file's section of the mux: '/**/<node>' (any namespace)."""
    return f'/**/{mux_node.rstrip("/").rsplit("/", 1)[-1]}'


def read_tuning(path: str) -> dict:
    """Return the tuning file's content ({} when there is none); raise when it is broken."""
    if not os.path.isfile(path):
        return {}
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict):
        raise ValueError(f'{path}: expected a mapping of node names')
    return data


def tuned(data: dict, section: str, sizes: dict | None) -> dict:
    """Return data with the field sizes of section set to sizes (None: removed), the rest kept."""
    out = dict(data)
    node = dict(out.get(section) or {})
    values = dict(node.get('ros__parameters') or {})
    for name in SIZES:
        values.pop(f'field.{name}', None)  # one spelling only: nested
    field = {k: v for k, v in dict(values.get('field') or {}).items() if k not in SIZES}
    if sizes:
        field.update({n: float(sizes[n]) for n in SIZES if n in sizes})
    values.pop('field', None)
    if field:
        values['field'] = field
    if values:
        out[section] = {**node, 'ros__parameters': values}
    else:
        out.pop(section, None)
    return out


def write_tuning(path: str, data: dict):
    """Write the tuning file atomically (a temporary file renamed); none when data is empty."""
    if not data:
        if os.path.exists(path):
            os.remove(path)
        return
    directory = os.path.dirname(path) or '.'
    os.makedirs(directory, exist_ok=True)
    fd, temp = tempfile.mkstemp(prefix='.tuning-', suffix='.yaml', dir=directory)
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as f:
            f.write(
                "# Tuned on the robot (the app's field_size, tag_localization): read by"
                ' dharma_bringup at start.\n'
            )
            yaml.safe_dump(data, f, default_flow_style=False, sort_keys=False)
        os.chmod(temp, 0o644)
        os.replace(temp, path)
    except BaseException:
        if os.path.exists(temp):
            os.remove(temp)
        raise


class FieldSize:
    """field_size: read, set (kept in the tuning file) or reset the protective field's sizes."""

    def __init__(self, commands, clients, log, cfg):
        # cfg: the bridge's commands section (mux_node, tuning_file)
        self._commands, self._clients, self._log, self._mux = commands, clients, log, cfg.mux_node
        self.get_service = f'{cfg.mux_node}/get_parameters'
        self.set_service = f'{cfg.mux_node}/set_parameters'
        self.tuning_file = os.path.expanduser(cfg.tuning_file)
        self.section = section_of(cfg.mux_node)

    def handlers(self) -> dict:
        """Return the field_size handler, always offered: every stack has the mux."""
        return {FIELD_SIZE: self._run}

    def keep(self, sizes: dict | None) -> str | None:
        """Write sizes into the tuning file (None: remove them); return why it failed or None."""
        try:
            data = tuned(read_tuning(self.tuning_file), self.section, sizes)
            write_tuning(self.tuning_file, data)
        except (OSError, ValueError, yaml.YAMLError) as error:
            self._log.error(
                'protective field size not saved', file=self.tuning_file, error=str(error)
            )
            return str(error)
        return None

    def _run(self, command, now: float):
        args = dict(command.args or {})
        refusal = size_refusal(args)
        if refusal is not None:
            self._commands.finish(command.id, False, refusal)
            return
        reset = args.pop(RESET, False)
        data: dict = {}  # the answer: the sizes in use after this command, and saved

        def read(response) -> tuple:
            current = read_values(response)
            if current is None:
                return False, f'{self._mux} has no field sizes'
            data.update(current, **args)
            if not reset:
                return True, 'protective field size'
            failed = self.keep(None)
            data['saved'] = failed is None
            if failed is not None:
                return True, f'saved sizes not removed: {failed}'
            self._log.warning('protective field size reset', file=self.tuning_file)
            return True, "saved sizes removed: the robot profile's apply after Dharma restarts"

        def kept(response) -> tuple:
            ok, message = set_judged(response)
            if not ok:
                return ok, message
            failed = self.keep(data)
            data['saved'] = failed is None
            self._log.warning('protective field size set from the app', id=command.id, **args)
            if failed is not None:
                return True, f'protective field size set, not saved: {failed}'
            return True, 'protective field size set and saved'

        steps = [Step(GetParameters, self.get_service, read_request(), judge=read)]
        if args:
            steps.append(Step(SetParameters, self.set_service, set_request(args), judge=kept))
        self._commands.chain(command.id, steps, now, data)
