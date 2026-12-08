from __future__ import annotations

from glob import glob

from setuptools import find_packages, setup

package_name = 'dharma_navigation'

setup(
    name=package_name,
    version='0.4.0',
    packages=find_packages(exclude=['test', 'test.*']),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml', 'README.md']),
        (f'share/{package_name}/launch', glob('launch/*.launch.py')),
        (f'share/{package_name}/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='Agus Darmawan',
    maintainer_email='darmawandeveloper@gmail.com',
    description=(
        'Path planner, route loader, path follower, reactive obstacle avoidance and docking.'
    ),
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'planner_node = dharma_navigation.planner_node:main',
            'path_loader_node = dharma_navigation.path_loader_node:main',
            'path_follower_node = dharma_navigation.path_follower_node:main',
            'obstacle_avoidance_node = dharma_navigation.obstacle_avoidance_node:main',
            'docking_node = dharma_navigation.docking_node:main',
        ],
        'dharma.controllers': [
            'holonomic = dharma_navigation.core.controllers.holonomic:HolonomicController',
            'pure_pursuit = dharma_navigation.core.controllers.pure_pursuit:PurePursuitController',
            'pid = dharma_navigation.core.controllers.pid:PidController',
            'lqr = dharma_navigation.core.controllers.lqr:LqrController',
            'stanley = dharma_navigation.core.controllers.stanley:StanleyController',
            'mppi = dharma_navigation.core.controllers.mppi:MppiController',
        ],
        'dharma.avoidance': [
            'braitenberg = dharma_navigation.core.avoidance.braitenberg:BraitenbergAvoidance',
            'vfh = dharma_navigation.core.avoidance.vfh:VfhAvoidance',
            'potential_field = '
            'dharma_navigation.core.avoidance.potential_field:PotentialFieldAvoidance',
            'follow_gap = dharma_navigation.core.avoidance.follow_gap:FollowGapAvoidance',
        ],
        'dharma.avoidance_modes': [
            'path_shift = dharma_navigation.core.avoidance_modes.path_shift:PathShiftMode',
            'reactive = dharma_navigation.core.avoidance_modes.reactive:ReactiveMode',
            'off = dharma_navigation.core.avoidance_modes.off:OffMode',
        ],
        'dharma.console': ['dharma_navigation = dharma_navigation.console:nodes'],
    },
)
