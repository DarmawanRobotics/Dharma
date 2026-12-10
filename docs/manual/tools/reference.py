"""Generate the reference tables of the manual from the Dharma sources."""

# python3 docs/manual/tools/reference.py [--src DIR] [--check]
# Parameters come from the configuration dataclasses (dharma_utils.config.entries), messages
# and services from dharma_interfaces; output: docs/manual/generated/*.tex. The packages are
# found by their package.xml anywhere under --src (default: src/ of this repository), so the
# layout of src/dharma may change. --check writes nothing and fails when a committed table
# differs from the code (CI). Python 3.10+ and numpy (the controller modules import it).

from __future__ import annotations

import argparse
import difflib
import importlib
from pathlib import Path
import re
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[3]
OUT = Path(__file__).resolve().parents[1] / 'generated'

# the packages whose modules the tables import, added to sys.path
PACKAGES = [
    'dharma_utils',
    'dharma_odometry',
    'dharma_localization',
    'dharma_perception',
    'dharma_mapping',
    'dharma_navigation',
    'dharma_neupan',
    'dharma_control',
    'dharma_health',
    'dharma_sim',
]
SKIP = {'build', 'install', 'log', 'node_modules'}

# table name -> list of (node, module, class, prefix)
TABLES = {
    'robot': [('every node', 'dharma_utils.robot', 'RobotProfile', 'robot.')],
    'odometry': [
        ('odometry_gate (wait_still)', 'dharma_odometry.core.config', 'StillConfig', ''),
        ('odometry_monitor_node', 'dharma_odometry.core.config', 'MonitorConfig', ''),
    ],
    'localization': [
        ('localization_node', 'dharma_localization.core.config', 'LocalizationConfig', ''),
    ],
    'perception': [
        ('lidar_sector_node', 'dharma_perception.core.config', 'PerceptionConfig', ''),
        ('aruco_detector_node', 'dharma_perception.core.aruco', 'ArucoConfig', ''),
    ],
    'mapping': [
        ('grid_mapper_node', 'dharma_mapping.core.config', 'MapperConfig', ''),
        ('site_manager_node', 'dharma_mapping.core.config', 'SiteConfig', ''),
        ('route_recorder_node', 'dharma_mapping.core.config', 'RecorderConfig', ''),
    ],
    'navigation': [
        ('planner_node', 'dharma_navigation.core.config.planner', 'PlannerConfig', ''),
        ('path_loader_node', 'dharma_navigation.core.config.loader', 'LoaderConfig', ''),
        ('path_follower_node', 'dharma_navigation.core.config.follower', 'FollowerConfig', ''),
        (
            'obstacle_avoidance_node',
            'dharma_navigation.core.config.avoidance',
            'AvoidanceConfig',
            '',
        ),
    ],
    'docking': [
        ('docking_node', 'dharma_navigation.core.config.docking', 'DockingConfig', ''),
    ],
    'controllers': [
        (
            f'path_follower_node: {name}',
            f'dharma_navigation.core.controllers.{module}',
            cls,
            f'{name}.',
        )
        for name, module, cls in [
            ('holonomic', 'holonomic', 'HolonomicConfig'),
            ('pure_pursuit', 'pure_pursuit', 'PurePursuitConfig'),
            ('pid', 'pid', 'PidConfig'),
            ('lqr', 'lqr', 'LqrConfig'),
            ('stanley', 'stanley', 'StanleyConfig'),
            ('mppi', 'mppi', 'MppiConfig'),
        ]
    ]
    + [  # a plugin of its own package (NeuPAN is optional, the configuration is not)
        (
            'path_follower_node: neupan (dharma_neupan)',
            'dharma_neupan.config',
            'NeuPANConfig',
            'neupan.',
        )
    ],
    'control': [
        ('control_mux_node', 'dharma_control.core.config', 'MuxConfig', ''),
        ('control_mux_node', 'dharma_control.core.config', 'FieldConfig', 'field.'),
        ('control_mux_node', 'dharma_utils.safety', 'KnownFreeConfig', 'known_free.'),
    ],
    'health': [
        ('health_monitor_node', 'dharma_health.core.config', 'HealthConfig', ''),
    ],
    'sim': [
        ('sim_robot_node', 'dharma_sim.core.config', 'SimConfig', ''),
    ],
}

SPECIAL = {
    '\\': r'\textbackslash{}',
    '&': r'\&',
    '%': r'\%',
    '$': r'\$',
    '#': r'\#',
    '_': r'\_\allowbreak{}',
    '{': r'\{',
    '}': r'\}',
    '~': r'\textasciitilde{}',
    '^': r'\textasciicircum{}',
}


def tex(text: str) -> str:
    """Escape plain text for LaTeX."""
    return ''.join(SPECIAL.get(c, c) for c in str(text))


def unit(text: str) -> str:
    """Typeset a unit such as m/s^2."""
    text = re.sub(r'\\textasciicircum\{\}(\d)', r'$^{\1}$', tex(text))
    return text.replace('/', r'/\allowbreak{}')


def value(v) -> str:
    """Typeset a default value."""
    if isinstance(v, bool):
        return 'true' if v else 'false'
    if isinstance(v, float):
        return f'{v:g}'
    if isinstance(v, (list, tuple)):
        return '[' + ', '.join(value(x) for x in v) + ']'
    if isinstance(v, str):
        if ' ' in v:
            return r'\texttt{' + tex(v) + '}'
        return r'\code{' + v + '}' if v else r'\code{""}'
    return tex(v)


def span(spec) -> str:
    """Typeset the range or the choices of a parameter."""
    if spec.choices:
        return ', '.join(value(c) if c == '' else tex(c) for c in spec.choices)
    lo = '' if spec.min is None else f'{spec.min:g}'
    hi = '' if spec.max is None or spec.max > 1e6 else f'{spec.max:g}'
    return f'{lo}..{hi}' if lo or hi else ''


def param_table(rows) -> str:
    """Return one longtable of parameter entries."""
    head = (
        '\\begin{small}\n\\begin{longtable}{@{}>{\\raggedright}p{0.25\\textwidth}'
        '>{\\raggedright}p{0.17\\textwidth}>{\\raggedright}p{0.10\\textwidth}'
        '>{\\raggedright}p{0.11\\textwidth}>{\\raggedright\\arraybackslash}p{0.25\\textwidth}@{}}'
        '\n\\toprule\n'
        'Parameter & Default & Unit & Range & Description \\\\\n\\midrule\n\\endhead\n'
        '\\bottomrule\n\\endfoot\n'
    )
    body = []
    for node, items in rows:
        body.append(f'\\multicolumn{{5}}{{@{{}}l}}{{\\textbf{{{tex(node)}}}}} \\\\\n')
        for e in items:
            mark = r'$^\dagger$' if not e.spec.live else ''
            body.append(
                f'\\code{{{e.name}}}{mark} & {value(e.default)} & {unit(e.spec.unit)} & '
                f'{span(e.spec)} & {tex(e.spec.doc)} \\\\\n'
            )
    return head + ''.join(body) + '\\end{longtable}\n\\end{small}\n'


def find_packages(src: Path) -> dict:
    """Return {package name: folder} of every package.xml under src."""
    found = {}
    for manifest in sorted(src.rglob('package.xml')):
        parts = manifest.relative_to(src).parts[:-1]
        if any(p in SKIP or p.startswith('.') for p in parts):
            continue
        match = re.search(r'<name>\s*([^<\s]+)\s*</name>', manifest.read_text(encoding='utf-8'))
        name = match.group(1) if match else manifest.parent.name
        if name in found:
            raise ValueError(f'package {name} twice: {found[name]} and {manifest.parent}')
        found[name] = manifest.parent
    return found


def package_roots(src: Path, names) -> list:
    """Return the folders of the named packages, failing on a missing one."""
    found = find_packages(src)
    missing = [n for n in names if n not in found]
    if missing:
        raise SystemExit(f'reference.py: no package.xml under {src} for {", ".join(missing)}')
    return [found[n] for n in names]


def write_params(out: Path):
    """Write params_<table>.tex for every table."""
    from dharma_utils.config import entries

    for table, specs in TABLES.items():
        rows = []
        for node, module, cls, prefix in specs:
            config = getattr(importlib.import_module(module), cls)
            rows.append((node, entries(config, prefix)))
        (out / f'params_{table}.tex').write_text(
            '% Generated by docs/manual/tools/reference.py; do not edit.\n' + param_table(rows),
            encoding='utf-8',
        )


def parse_interface(path: Path):
    """Return (constants, sections of fields) of a .msg or .srv file."""
    constants, sections, fields = [], [], []
    for raw in path.read_text(encoding='utf-8').splitlines():
        if raw.strip() == '---':
            sections.append(fields)
            fields = []
            continue
        line, _, comment = raw.partition('#')
        parts = line.split()
        if len(parts) < 2:
            continue
        if '=' in line:
            name, _, val = ' '.join(parts[1:]).partition('=')
            constants.append((parts[0], name.strip(), val.strip(), comment.strip()))
        else:
            fields.append((parts[0], parts[1], comment.strip()))
    sections.append(fields)
    return constants, sections


def interface_block(path: Path) -> str:
    """Return a table for one interface."""
    constants, sections = parse_interface(path)
    kind = 'msg' if path.suffix == '.msg' else 'srv'
    out = [
        f'\\subsection*{{\\texorpdfstring{{\\code{{{path.stem}}}}}{{{path.stem}}} ({kind})}}\n',
        (
            '\\begin{small}\n\\begin{tabularx}{\\textwidth}{@{}p{0.25\\textwidth}'
            'p{0.25\\textwidth}X@{}}\n\\toprule\n'
        ),
    ]
    if constants:
        out.append('\\multicolumn{3}{@{}l}{\\emph{constants}} \\\\\n')
        for typ, name, val, comment in constants:
            out.append(f'\\code{{{name}}} = {tex(val)} & \\code{{{typ}}} & {tex(comment)} \\\\\n')
    titles = ['request', 'response'] if kind == 'srv' else ['fields']
    if len(titles) != len(sections):
        raise ValueError(f'{path.name}: {len(sections)} sections, expected {len(titles)}')
    for title, fields in zip(titles, sections):
        out.append(f'\\multicolumn{{3}}{{@{{}}l}}{{\\emph{{{title}}}}} \\\\\n')
        if not fields:
            out.append('\\multicolumn{3}{@{}l}{(empty)} \\\\\n')
        for typ, name, comment in fields:
            out.append(f'\\code{{{name}}} & \\code{{{typ}}} & {tex(comment)} \\\\\n')
    out.append('\\bottomrule\n\\end{tabularx}\n\\end{small}\n')
    return ''.join(out)


def write_interfaces(root: Path, out: Path):
    """Write interfaces.tex from the dharma_interfaces folder root."""
    parts = ['% Generated by docs/manual/tools/reference.py; do not edit.\n']
    for folder, title in (('msg', 'Messages'), ('srv', 'Services')):
        parts.append(f'\\section{{{title}}}\n')
        for path in sorted((root / folder).glob(f'*.{folder}')):
            parts.append(interface_block(path))
    (out / 'interfaces.tex').write_text(''.join(parts), encoding='utf-8')


def generate(src: Path, out: Path):
    """Write every generated file of the packages under src into out."""
    for root in package_roots(src, PACKAGES):
        sys.path.insert(0, str(root))
    (interfaces,) = package_roots(src, ['dharma_interfaces'])
    out.mkdir(parents=True, exist_ok=True)
    write_params(out)
    write_interfaces(interfaces, out)


def differences(fresh: Path, committed: Path) -> list:
    """Return the unified diff lines between two folders of generated files."""
    lines = []
    names = sorted(
        {p.name for p in fresh.glob('*.tex')} | {p.name for p in committed.glob('*.tex')}
    )
    for name in names:
        old, new = committed / name, fresh / name
        a = old.read_text(encoding='utf-8').splitlines(True) if old.exists() else []
        b = new.read_text(encoding='utf-8').splitlines(True) if new.exists() else []
        lines += difflib.unified_diff(a, b, f'committed/{name}', f'generated/{name}')
    return lines


def main():
    """Parse arguments, then write (or check) every generated file."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--src', type=Path, default=ROOT / 'src', help='dir with the packages')
    parser.add_argument('--check', action='store_true', help='compare, write nothing')
    args = parser.parse_args()
    if not args.check:
        generate(args.src, OUT)
        return
    with tempfile.TemporaryDirectory() as tmp:
        generate(args.src, Path(tmp))
        diff = differences(Path(tmp), OUT)
    if diff:
        sys.stdout.writelines(diff)
        sys.exit(
            'docs/manual/generated differs from the code: run `make -C docs reference`, '
            'rebuild the manual (`make -C docs pdf`) and commit both'
        )
    print('docs/manual/generated matches the code')


if __name__ == '__main__':
    main()
