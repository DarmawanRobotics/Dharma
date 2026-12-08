"""config:= names the robot config folder: its files, its sites/, DHARMA_ROBOT_CONFIG."""

from __future__ import annotations

import shutil

import pytest
from stub_product import PRODUCT, PRODUCT_ROOT
from test_launch import declared, notes, resolved, run, text
import yaml

from dharma_bringup import bringup, folder, stack
from dharma_bringup import launch as product_launch


@pytest.fixture
def robot_folder(packages, tmp_path):
    """Return a robot config folder: the stub product's files, outside any package."""
    path = tmp_path / 'robots' / 'acme'
    shutil.copytree(PRODUCT_ROOT / 'config', path)
    return path


def test_the_folder_is_the_config_argument(robot_folder):
    actions = run(product_launch.robot(), config=str(robot_folder))
    assert notes(actions)[0].startswith(f'{robot_folder}: robot ')
    assert str(robot_folder / 'robot.yaml') in notes(actions)[0]
    assert str(robot_folder / 'stack.yaml') in notes(actions)[0]


def test_the_variable_is_the_default_and_the_command_line_wins(robot_folder, monkeypatch):
    monkeypatch.setenv(folder.CONFIG_ENV, str(robot_folder))
    assert declared(product_launch.robot())['config'] == str(robot_folder)
    assert declared(product_launch.sim())['config'] == str(robot_folder)
    assert notes(run(product_launch.robot()))[0].startswith(str(robot_folder))
    other = robot_folder.parent / 'other'
    shutil.copytree(robot_folder, other)
    assert notes(run(product_launch.robot(), config=str(other)))[0].startswith(str(other))
    assert declared(product_launch.robot(PRODUCT))['config'] == PRODUCT  # robot(config) wins


def test_a_package_name_reads_its_share_config(packages):
    assert notes(run(product_launch.robot(), config=PRODUCT))[0].startswith(f'{PRODUCT}: robot ')


def test_the_robot_launch_needs_a_folder_with_a_robot_file(robot_folder):
    with pytest.raises(bringup.BringupError, match='DHARMA_ROBOT_CONFIG'):
        run(product_launch.robot())
    with pytest.raises(bringup.BringupError, match='no robot config folder'):
        run(product_launch.robot(), config=str(robot_folder / 'nowhere'))
    (robot_folder / 'robot.yaml').unlink()
    with pytest.raises(bringup.BringupError, match=r'has no robot\.yaml'):
        run(product_launch.robot(), config=str(robot_folder))
    robot_params = str(PRODUCT_ROOT / 'config' / 'robot.yaml')  # robot_params:= instead
    assert notes(run(product_launch.robot(), config=str(robot_folder), robot_params=robot_params))


def test_every_file_but_the_robot_file_is_optional(robot_folder):
    for name in ('stack.yaml', 'sim.yaml'):
        (robot_folder / name).unlink()
    assert notes(run(product_launch.robot(), config=str(robot_folder)))
    assert notes(run(product_launch.sim(), config=str(robot_folder)))
    assert notes(run(product_launch.sim()))  # no folder: the stack defaults on the simulator


def test_the_folders_sites_are_the_default_sites_dir(robot_folder):
    assert resolved(product_launch.robot(), config=str(robot_folder))['sites_dir'] == ''
    (robot_folder / 'sites').mkdir()
    sites = str(robot_folder / 'sites')
    assert resolved(product_launch.robot(), config=str(robot_folder))['sites_dir'] == sites
    # bringup.yaml and the command line name another; the simulator keeps its own
    given = resolved(product_launch.robot(), config=str(robot_folder), sites_dir='/s')
    assert given['sites_dir'] == '/s'
    (robot_folder / 'bringup.yaml').write_text(yaml.safe_dump({'sites_dir': '/maps'}))
    assert resolved(product_launch.robot(), config=str(robot_folder))['sites_dir'] == '/maps'
    simulator = product_launch.sim_defaults()['sites_dir']
    assert resolved(product_launch.sim(), config=str(robot_folder))['sites_dir'] == simulator


def test_the_folders_bringup_file_sets_the_defaults(robot_folder):
    (robot_folder / 'bringup.yaml').write_text(yaml.safe_dump({'docking': True}))
    assert resolved(product_launch.robot(), config=str(robot_folder))['docking'] == 'true'
    assert resolved(product_launch.sim(), config=str(robot_folder))['docking'] == 'true'
    given = resolved(product_launch.robot(), config=str(robot_folder), docking='false')
    assert given['docking'] == 'false'


def test_the_includes_do_not_see_the_config_argument():
    from launch.actions import UnsetLaunchConfiguration

    from dharma_bringup import launch_utils

    scope = launch_utils.isolated([]).get_sub_entities()
    unset = [a for a in scope if isinstance(a, UnsetLaunchConfiguration)]
    assert folder.CONFIG in {text(a.name) for a in unset}
    assert 'config' not in stack.Options.__dataclass_fields__  # no argument of the stack


def test_a_folder_without_a_robot_file_does_not_hide_the_package(packages, tmp_path, monkeypatch):
    # an old product launch robot('my_bringup') run where its source folder is the cwd's
    monkeypatch.chdir(tmp_path)
    (tmp_path / PRODUCT).mkdir()
    assert folder.config_folder(PRODUCT) == PRODUCT
    assert notes(run(product_launch.robot(PRODUCT)))[0].startswith(f'{PRODUCT}: robot ')
    shutil.copy(PRODUCT_ROOT / 'config' / 'robot.yaml', tmp_path / PRODUCT)
    assert folder.config_folder(PRODUCT) == str(tmp_path / PRODUCT)  # a robot folder wins


def test_a_folder_without_a_robot_file_is_a_folder_for_sim(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    (tmp_path / 'sim_only').mkdir()
    assert folder.config_folder('sim_only') == str(tmp_path / 'sim_only')  # no such package


def test_a_name_that_is_neither_names_both_meanings(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    with pytest.raises(bringup.BringupError) as error:
        folder.config_folder('acme_robto')
    assert str(tmp_path / 'acme_robto') in str(error.value)
    assert "package 'acme_robto' is not built" in str(error.value)
    with pytest.raises(bringup.BringupError, match='no robot config folder') as error:
        folder.config_folder('./acme_robto')
    assert 'package' not in str(error.value)  # a path names no package
