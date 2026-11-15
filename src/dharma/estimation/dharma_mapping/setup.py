from __future__ import annotations

from glob import glob

from setuptools import find_packages, setup

package_name = 'dharma_mapping'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test', 'test.*']),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
        (f'share/{package_name}/launch', glob('launch/*.launch.py')),
        (f'share/{package_name}/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='Agus Darmawan',
    maintainer_email='darmawandeveloper@gmail.com',
    description='Occupancy grid mapping, sites (map, fiducials, routes) and route teaching.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'grid_mapper_node = dharma_mapping.grid_mapper_node:main',
            'site_manager_node = dharma_mapping.site_manager_node:main',
            'route_recorder_node = dharma_mapping.route_recorder_node:main',
        ],
        'dharma.console': ['dharma_mapping = dharma_mapping.console:nodes'],
    },
)
