from __future__ import annotations

import os
from types import SimpleNamespace

from dharma_console.core.monitor import status
from dharma_console.core.monitor.generic import diagnostics, generic
from dharma_console.core.monitor.panels import LogLine, Received, build_panels, log_lines, watches
from dharma_console.core.monitor.report import report_text, write_report
from dharma_console.core.monitor.system import SystemReader, process_name, system_lines
from dharma_console.core.monitor.text import Line, enum_label, fmt, worst
from dharma_console.core.product import Panel, Product


class Control(SimpleNamespace):
    MODE_AUTO, MODE_REMOTE = 0, 1
    FIELD_OFF, FIELD_CLEAR, FIELD_LIMITED, FIELD_STOP, FIELD_STALE, FIELD_BLIND = range(6)

    @staticmethod
    def get_fields_and_field_types():
        return {'mode': 'uint8', 'field': 'uint8', 'estop': 'boolean'}


class Nav(SimpleNamespace):
    INACTIVE, JOINING, FOLLOWING, APPROACHING, DWELLING, PAUSED, BLOCKED, OFF_PATH = range(8)


def control(**kw):
    values = {'mode': 0, 'remote_source': '', 'docking_source': '', 'estop': False}
    values['estop_reasons'] = []
    values.update(armed=True, field=1)
    values.update(clearance=float('inf'), speed_scale=1.0)
    values.update(kw)
    return Control(**values)


def test_enum_labels_use_the_field_prefix():
    msg = control(mode=1, field=3)
    assert enum_label(msg, 'mode', 1) == 'REMOTE'
    assert enum_label(msg, 'field', 3) == 'STOP'
    assert enum_label(Nav(state=7), 'state', 7) == 'OFF_PATH'
    assert enum_label(Nav(state=42), 'state', 42) == '42'


def test_control_lines_flag_the_estop():
    lines = status.control(control(mode=1, remote_source='handheld', estop=True))
    assert lines[0].text == 'Mode: REMOTE (handheld)'
    assert lines[1] == Line('E-STOP engaged: no reason given', 'error')
    assert 'clearance inf m' in lines[-1].text


def test_control_mode_names_the_docking_source():
    assert status.control(control(docking_source='docking'))[0].text == 'Mode: AUTO (docking)'
    assert status.control(control())[0].text == 'Mode: AUTO'


def test_control_without_docking_source_field():
    msg = control()
    del msg.docking_source
    assert status.control(msg)[0].text == 'Mode: AUTO'


def test_navigation_progress_and_pauses():
    msg = Nav(state=5, index=3, count=10, remaining=12.0, cross_track=0.1, message='')
    msg.pause_reasons = ['operator']
    lines = status.navigation(msg)
    assert lines[0] == Line('Route: PAUSED', 'warn')
    assert lines[1].text.startswith('waypoint 3/10, 12.0 m to go')
    assert lines[2] == Line('paused: operator', 'warn')


def test_battery_in_either_scale():
    full = SimpleNamespace(percentage=0.9, voltage=25.1, power_supply_status=1)
    low = SimpleNamespace(percentage=8.0, voltage=21.0, power_supply_status=2)
    assert status.battery(full)[0] == Line('Battery: 90 %, 25.1 V, charging', 'ok')
    assert status.battery(low)[0].level == 'error'


def test_diagnostics_problems_first_and_byte_levels():
    items = [
        SimpleNamespace(level=b'\x00', name='health: sensor:/a', message='/a 10.0 Hz'),
        SimpleNamespace(level=b'\x02', name='health: node:/b', message='/b not running'),
    ]
    lines = diagnostics(SimpleNamespace(status=items))
    assert lines == [Line('/b not running', 'error'), Line('/a 10.0 Hz', 'ok')]


def test_generic_lines_of_any_message():
    inner = SimpleNamespace(x=1.5, y=2.0)
    msg = SimpleNamespace(name='queue', size=3, active=True, items=[1, 2], pose=inner)
    texts = [line.text for line in generic(msg)]
    assert texts == ['name: queue', 'size: 3', 'active: yes', 'items: [1, 2]', 'pose.x: 1.50',
                     'pose.y: 2.00']  # fmt: skip


def test_json_strings_become_key_value_lines():
    msg = SimpleNamespace(data='{"queue": 2, "model": {"name": "qwen"}, "last": [1, 2]}')
    texts = [line.text for line in generic(msg)]
    assert texts == ['queue: 2', 'model.name: qwen', 'last: [1, 2]']
    assert generic(SimpleNamespace(data='plain text'))[0].text == 'data: plain text'


def test_a_json_status_may_carry_its_level():
    msg = SimpleNamespace(data='{"status": "offline", "level": "error"}')
    msg.get_fields_and_field_types = lambda: {'data': 'string'}
    assert generic(msg) == [Line('status: offline', 'error')]


def test_formatting_helpers():
    assert fmt(float('inf')) == 'inf' and fmt(None) == '-' and fmt(0.123) == '0.12'
    assert worst(['ok', 'warn', 'info']) == 'warn'


def test_panels_in_order_with_missing_data():
    product = Product(battery_topic='/robot/battery', panels=(Panel('Queue', 'q', 'x/msg/Q'),))
    received = {'control/status': Received(control(), 1.0)}
    logs = [LogLine(0.0, 30, 'planner_node', 'no path'), LogLine(0.0, 20, 'x', 'info')]
    panels = build_panels(product, received, [Line('CPU 5 %')], logs, now=4.0)
    titles = [p.title for p in panels]
    assert titles == [
        'Robot',
        'Navigation',
        'Localization',
        'Health',
        'System',
        'Queue',
        'Warnings',
    ]
    assert panels[1].lines == (Line('no status yet', 'dim'),)
    assert panels[-1].lines[0].text.endswith('planner_node: no path')
    assert {w.topic for w in watches(product)} >= {'/robot/battery', 'diagnostics', 'q'}
    assert log_lines([]) == [Line('none', 'ok')]


def test_report_text_and_file(tmp_path):
    product = Product(title='Demo Bot', report_commands=('echo hello',))
    panels = build_panels(product, {}, [Line('CPU 5 %', 'ok')], [], now=0.0)
    text = report_text(product, panels, [LogLine(0.0, 40, 'n', 'boom')])
    assert '== System\n  CPU 5 %' in text
    assert 'ERROR n: boom' in text
    assert text.rstrip().endswith('hello')
    path = write_report(str(tmp_path), product.title, text)
    assert os.path.basename(path).startswith('demo-bot-report-')


def fake_proc(root, pid: int, ticks: int, cmdline: bytes):
    d = root / str(pid)
    d.mkdir(parents=True, exist_ok=True)
    fields = ['S'] + ['0'] * 10 + [str(ticks), '0'] + ['0'] * 8 + ['100']
    (d / 'stat').write_text(f'{pid} (proc name) ' + ' '.join(fields))
    (d / 'cmdline').write_bytes(cmdline)


def test_busiest_processes_and_names(tmp_path):
    root = tmp_path / 'proc'
    node = b'/usr/bin/python3\0/ws/lib/pkg/planner_node\0--ros-args\0-r\0__node:=planner\0'
    fake_proc(root, 10, 100, node)
    fake_proc(root, 11, 100, b'/usr/bin/python3\0/ws/lib/pkg/fleet_node\0')
    (root / 'uptime').write_text('7200.5 100.0\n')
    reader = SystemReader(proc=str(root))
    assert reader.read(processes=False).procs == ()
    assert all(p.cpu == 0.0 for p in reader.read().procs)  # sampled over PROC_SAMPLE_SEC
    fake_proc(root, 10, 400, node)
    snapshot = reader.read()
    assert [p.name for p in snapshot.procs] == ['planner', 'fleet_node']
    assert snapshot.procs[0].cpu > snapshot.procs[1].cpu
    assert snapshot.uptime_sec == 7200.5
    assert process_name(str(root / '99')) == '?'
    texts = [line.text for line in system_lines(snapshot)]
    assert any(t.startswith('CPU') for t in texts) and any('planner' in t for t in texts)
