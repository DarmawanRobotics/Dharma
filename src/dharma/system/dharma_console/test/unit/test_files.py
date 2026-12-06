from __future__ import annotations

import os

from dharma_console.core.envfile import EnvFile, parse_example, quote, unquote
from dharma_console.core.envstore import EnvStore
from dharma_console.core.files import sudo_commands, writable, write_direct
from dharma_console.core.sitefile import SiteFile

SITE = """\
# site of the demo robot
teleop_udp_node:
  ros__parameters:
    token: "secret" # shared with the handheld

docking_node:
  ros__parameters:
    hooks.sit: [""]
    goal.distance: 0.75
"""


def test_set_keeps_comments_quotes_and_style():
    site = SiteFile(SITE)
    site.set('teleop_udp_node', 'robot_commands', ('stand_up', 'sit_down'))
    site.set('docking_node', 'hooks.stand', ('',))
    site.set('docking_node', 'goal.distance', 0.6)
    text = site.text()
    assert '# site of the demo robot' in text
    assert 'token: "secret" # shared with the handheld' in text
    assert 'robot_commands: [stand_up, sit_down]' in text
    assert 'hooks.stand: [' in text
    assert 'goal.distance: 0.6' in text


def test_set_nests_new_parameters_and_creates_sections():
    site = SiteFile(SITE)
    site.set('/lidar_sector_node', 'filter.height_min', 0.12)
    site.set('lidar_sector_node', 'filter.height_max', 1.5)
    text = site.text()
    assert '/lidar_sector_node:\n  ros__parameters:\n    filter:\n      height_min: 0.12\n' in text
    assert '      height_max: 1.5' in text


def test_a_wildcard_namespace_section_is_edited_in_place():
    site = SiteFile('/**/docking_node:\n  ros__parameters:\n    goal.distance: 0.75\n')
    site.set('docking_node', 'goal.distance', 0.6)
    assert site.text() == '/**/docking_node:\n  ros__parameters:\n    goal.distance: 0.6\n'
    assert site.remove('docking_node', 'goal.distance')
    assert site.text() == ''


def test_a_full_name_section_is_edited_in_place():
    site = SiteFile('/m20/docking_node:\n  ros__parameters:\n    goal.distance: 0.75\n', '/m20')
    site.set('docking_node', 'goal.distance', 0.6)
    assert site.text() == '/m20/docking_node:\n  ros__parameters:\n    goal.distance: 0.6\n'


def test_a_section_of_another_namespace_is_left_alone():
    site = SiteFile('/front/lidar:\n  ros__parameters:\n    frame: f\n', 'm20')
    site.set('lidar', 'frame', 'x')
    assert not site.remove('lidar', 'missing')
    assert site.text() == (
        '/front/lidar:\n  ros__parameters:\n    frame: f\n'
        '/**/lidar:\n  ros__parameters:\n    frame: x\n'
    )


def test_a_new_section_is_keyed_for_the_node_under_any_namespace():
    site = SiteFile('n:\n  ros__parameters:\n    a: 1\n', 'm20')
    site.set('n', 'b', 2)
    assert site.text() == (
        'n:\n  ros__parameters:\n    a: 1\n/**/n:\n  ros__parameters:\n    b: 2\n'
    )
    plain = SiteFile()
    plain.set('n', 'b', 2)
    assert plain.text() == '/**/n:\n  ros__parameters:\n    b: 2\n'


def test_a_new_section_of_a_node_outside_the_namespace_keeps_its_name():
    site = SiteFile('', 'm20')
    site.set('/k', 'a', 1)
    site.set('/front/lidar', 'b', 2)
    assert site.text() == (
        '/k:\n  ros__parameters:\n    a: 1\n/front/lidar:\n  ros__parameters:\n    b: 2\n'
    )


def test_a_sub_node_of_the_robot_is_keyed_by_its_full_name():
    site = SiteFile('/front/lidar:\n  ros__parameters:\n    a: 1\n', 'm20')
    site.set('front/lidar', 'b', 2)
    assert site.text() == (
        '/front/lidar:\n  ros__parameters:\n    a: 1\n'
        '/m20/front/lidar:\n  ros__parameters:\n    b: 2\n'
    )
    wild = SiteFile('/**/front/lidar:\n  ros__parameters:\n    a: 1\n', 'm20')
    wild.set('front/lidar', 'a', 3)
    assert wild.text() == '/**/front/lidar:\n  ros__parameters:\n    a: 3\n'


def test_a_slashed_node_name_finds_its_section():
    site = SiteFile('/**/docking_node:\n  ros__parameters:\n    goal.distance: 0.75\n')
    site.set('/docking_node', 'hooks.sit', 'x')
    site.set('/**/docking_node', 'goal.speed', 0.2)
    text = site.text()
    assert text.count('docking_node:') == 1
    assert 'goal.distance: 0.75' in text and 'sit: x' in text and 'speed: 0.2' in text


def test_on_foxy_a_new_section_gets_the_full_name():
    site = SiteFile('/**/n:\n  ros__parameters:\n    a: 1\n', 'm20', wildcard=False)
    site.set('n', 'a', 2)
    assert site.text() == (
        '/**/n:\n  ros__parameters:\n    a: 1\n/m20/n:\n  ros__parameters:\n    a: 2\n'
    )
    plain = SiteFile('', wildcard=False)
    plain.set('n', 'a', 2)
    assert plain.text() == '/n:\n  ros__parameters:\n    a: 2\n'


def test_remove_prunes_empty_sections():
    site = SiteFile(SITE)
    assert site.remove('teleop_udp_node', 'token')
    assert 'teleop_udp_node' not in site.text()
    assert not site.remove('teleop_udp_node', 'token')
    site.set('a_node', 'x.y.z', 1)
    site.set('a_node', 'x.w', 2)
    site.remove('a_node', 'x.y.z')
    assert 'x:\n      w: 2' in site.text()


def test_empty_site_file():
    site = SiteFile('')
    assert site.text() == ''
    site.set('n', 'a', True)
    assert site.text() == '/**/n:\n  ros__parameters:\n    a: true\n'


def test_example_docs_are_shared_by_the_keys_below_them():
    keys = {k.name: k for k in parse_example(open_example())}
    assert keys['ROBOT_ID'].doc == ''  # the file header is nobody's doc
    assert keys['PEOPLE'].doc == keys['INSPECTION'].doc == 'Extras, off by default'
    assert keys['PEOPLE'].is_bool and not keys['SITES_DIR'].is_bool
    assert keys['SITES_DIR'].default == '/home/robot/sites'


def open_example() -> str:
    return (
        '# /etc/demo/demo.env\nROBOT_ID=robot-01\n# Extras, off by default\n'
        'PEOPLE=false\nINSPECTION=false\n\nSITES_DIR="/home/robot/sites"\n'
    )


def test_env_file_edits_in_place_and_quotes():
    env = EnvFile('# comment\nA=1\nexport B="two words"\n')
    assert env.get('B') == 'two words'
    env.set('A', '2')
    env.set('C', 'a b')
    assert env.text() == '# comment\nA=2\nexport B="two words"\nC="a b"\n'
    assert quote('') == '""' and quote('/a/b') == '/a/b' and quote('$x') == '"\\$x"'
    assert unquote('"a b"') == 'a b'


def test_env_store_values_and_changes():
    store = EnvStore(parse_example(open_example()), EnvFile('ROBOT_ID=demo\nEXTRA=1\n'))
    people = store.key('PEOPLE')
    assert store.value(people) == 'false' and store.source(people) == 'example'
    assert store.key('EXTRA').doc == 'not in the example file'
    store.set(people, 'true')
    store.set(store.key('ROBOT_ID'), 'demo')  # unchanged: no edit
    assert [c.key.name for c in store.changes()] == ['PEOPLE']
    assert store.text() == 'ROBOT_ID=demo\nEXTRA=1\nPEOPLE=true\n'
    store.commit()
    assert store.source(people) == 'env' and not store.pending


def test_write_direct_keeps_a_backup(tmp_path):
    path = tmp_path / 'site.yaml'
    path.write_text('old\n')
    assert writable(str(path))
    write_direct(str(path), 'new\n')
    assert path.read_text() == 'new\n'
    assert (tmp_path / 'site.yaml.bak').read_text() == 'old\n'


def test_sudo_commands_keep_mode_and_owner(tmp_path):
    path = tmp_path / 'site.yaml'
    path.write_text('x\n')
    os.chmod(path, 0o640)
    commands = sudo_commands(str(path), '/tmp/new')
    assert commands[0] == ['sudo', 'cp', '-p', str(path), f'{path}.bak']
    assert commands[1][:4] == ['sudo', 'install', '-m', '640']
    missing = sudo_commands(str(tmp_path / 'etc' / 'new.yaml'), '/tmp/new')
    assert missing[0][:3] == ['sudo', 'mkdir', '-p']
    assert missing[1][3:8] == ['644', '-o', 'root', '-g', 'root']
