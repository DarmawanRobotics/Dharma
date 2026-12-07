from __future__ import annotations

from glob import glob

from setuptools import find_packages, setup

package_name = 'dharma_sim'

setup(
    name=package_name,
    version='0.3.0',
    packages=find_packages(exclude=['test', 'test.*']),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
        (f'share/{package_name}/launch', glob('launch/*.launch.py')),
        (f'share/{package_name}/config', glob('config/*.yaml')),
        (f'share/{package_name}/config/worlds', glob('config/worlds/*.yaml')),
        (f'share/{package_name}/config/scenarios', glob('config/scenarios/*.yaml')),
        (f'share/{package_name}/config/routes', glob('config/routes/*.csv')),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='Agus Darmawan',
    maintainer_email='darmawandeveloper@gmail.com',
    description='Software-in-the-loop robot for the Dharma stack: body, LiDAR, odometry.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'sim_robot_node = dharma_sim.sim_robot_node:main',
        ],
        'dharma.console': ['dharma_sim = dharma_sim.console:nodes'],
    },
)
