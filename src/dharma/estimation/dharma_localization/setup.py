from __future__ import annotations

from glob import glob

from setuptools import find_packages, setup

package_name = 'dharma_localization'

setup(
    name=package_name,
    version='0.4.0',
    packages=find_packages(exclude=['test', 'test.*']),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
        (f'share/{package_name}/launch', glob('launch/*.launch.py')),
        (f'share/{package_name}/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Agus Darmawan',
    maintainer_email='darmawandeveloper@gmail.com',
    description='map->odom from an EKF fed by fiducials, pose estimates and scan matching.',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'localization_node = dharma_localization.localization_node:main',
        ],
        'dharma.console': ['dharma_localization = dharma_localization.console:nodes'],
    },
)
