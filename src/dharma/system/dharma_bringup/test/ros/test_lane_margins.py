"""The lane margins of a stack file against the LiDAR self-filter band and the follower guard."""

from __future__ import annotations

import shutil

from example import example
import pytest
import yaml

from dharma_bringup import check


@pytest.fixture
def stack_file(tmp_path):
    """Write node -> {parameter: value} as a stack file; return its path."""
    if not check.console_entries():
        pytest.skip('no dharma.console entry point: the stack is not built')

    def write(sections: dict) -> str:
        data = {f'/**/{node}': {'ros__parameters': p} for node, p in sections.items()}
        path = tmp_path / 'stack.yaml'
        path.write_text(yaml.safe_dump(data))
        return str(path)

    return write


def test_the_package_defaults_hold():
    if not check.console_entries():
        pytest.skip('no dharma.console entry point: the stack is not built')
    assert check.margin_problems([]) == []


def test_a_narrow_aisle_profile_holds(stack_file):
    # the Lynx S10 Pro's: 2 cm beyond the band, the shift 1 cm beyond the guard
    path = stack_file(
        {
            'control_mux_node': {'field.lateral_margin': 0.07},
            'path_follower_node': {'safety.lateral_margin': 0.07, 'path_shift.clearance': 0.08},
        }
    )
    assert check.margin_problems([path]) == []


@pytest.mark.parametrize(
    ('node', 'name'),
    [
        ('control_mux_node', 'field.lateral_margin'),
        ('path_follower_node', 'safety.lateral_margin'),
    ],
)
def test_a_lane_inside_the_self_filter_band_is_a_problem(stack_file, node, name):
    # a wall 0-5 cm ahead is filtered out as the robot itself: the lane must reach beyond it
    problems = check.margin_problems([stack_file({node: {name: 0.05}})])
    assert len(problems) == 1 and name in problems[0] and 'filter.self_margin' in problems[0]
    assert check.margin_problems([stack_file({node: {name: 0.06}})]) == []


def test_a_narrower_band_lets_the_lanes_narrow(stack_file):
    lanes = {'field.lateral_margin': 0.04}
    path = stack_file(
        {'lidar_sector_node': {'filter.self_margin': 0.03}, 'control_mux_node': lanes}
    )
    assert check.margin_problems([path]) == []
    path = stack_file({'lidar_sector_node': {'filter.self_margin': 0.1}})
    assert len(check.margin_problems([path])) == 2  # the defaults' 0.1 m lanes are in the band


def test_the_lanes_are_checked_against_the_side_band(stack_file):
    # a wide front band for a LiDAR guard does not widen the lanes beside the body
    lanes = {'control_mux_node': {'field.lateral_margin': 0.05}}
    front = {'filter.self_margin': 0.10}
    assert len(check.margin_problems([stack_file({'lidar_sector_node': front, **lanes})])) == 2
    front['filter.self_margin_side'] = 0.04
    assert check.margin_problems([stack_file({'lidar_sector_node': front, **lanes})]) == []
    side = {'filter.self_margin_side': 0.06}
    problems = check.margin_problems([stack_file({'lidar_sector_node': side, **lanes})])
    assert len(problems) == 1 and 'filter.self_margin_side 0.06' in problems[0]


def test_a_path_shift_closer_than_the_guard_is_a_problem(stack_file):
    path = stack_file({'path_follower_node': {'path_shift.clearance': 0.08}})
    problems = check.margin_problems([path])
    assert len(problems) == 1 and 'path_shift.clearance 0.08' in problems[0]


def test_the_folder_check_reports_the_margins(tmp_path, stack_file):
    folder = tmp_path / 'robot'
    shutil.copytree(example(), folder)
    shutil.copy(stack_file({'control_mux_node': {'field.lateral_margin': 0.05}}), folder)
    problems = check.check_folder(str(folder))
    assert [p for p in problems if 'filter.self_margin' in p] == [
        f'{folder}: stack.yaml: control_mux_node field.lateral_margin 0.05 m must be 0.01 m'
        ' beyond lidar_sector_node filter.self_margin 0.05 m: a wall in the band is not seen'
    ]


def test_a_guard_pass_margin_below_the_field_margin_is_a_problem(stack_file):
    path = stack_file({'path_follower_node': {'safety.pass_margin': 0.07},
                       'control_mux_node': {'field.margin': 0.09}})  # fmt: skip
    problems = check.margin_problems([path])
    assert len(problems) == 1 and 'safety.pass_margin 0.07' in problems[0]


def test_a_field_margin_or_turn_gap_inside_the_band_is_a_problem(stack_file, tmp_path):
    lanes = {'field.lateral_margin': 0.12, 'field.margin': 0.09}
    path = stack_file({'lidar_sector_node': {'filter.self_margin': 0.10},
                       'control_mux_node': lanes,
                       'path_follower_node': {'safety.lateral_margin': 0.12,
                                              'path_shift.clearance': 0.12}})  # fmt: skip
    problems = check.margin_problems([path])
    assert len(problems) == 1 and 'field.margin 0.09' in problems[0]
    robot = tmp_path / 'robot.yaml'
    turn = {'robot': {'limits': {'turn_front_clearance': 0.08}}}
    robot.write_text(yaml.safe_dump({'/**': {'ros__parameters': turn}}))
    problems = check.margin_problems([path], robot=str(robot))
    assert any('turn_front_clearance 0.08' in p for p in problems)


def test_static_sizes_inside_the_band_are_a_problem_while_the_feature_is_on(stack_file):
    # field.static_*: a static wall the field lets closer than the band vanishes from the scan
    sizes = {'field.static_margin': 0.03, 'field.static_lateral_margin': 0.02}
    assert check.margin_problems([stack_file({'control_mux_node': sizes})]) == []  # off
    on = {'field.static_enabled': True, **sizes}
    problems = check.margin_problems([stack_file({'control_mux_node': on})])
    assert len(problems) == 2
    assert 'field.static_lateral_margin 0.02' in problems[0] and 'self_margin' in problems[0]
    assert 'field.static_margin 0.03' in problems[1]
    beyond = {'field.static_enabled': True, 'field.static_margin': 0.06}
    beyond['field.static_lateral_margin'] = 0.06
    assert check.margin_problems([stack_file({'control_mux_node': beyond})]) == []
    moving = {'field.static_enabled': True}  # the defaults: the moving sizes, checked as such
    assert check.margin_problems([stack_file({'control_mux_node': moving})]) == []
