from __future__ import annotations

from glob import glob

from setuptools import find_packages, setup

package_name = 'dharma_odometry'

setup(
    name=package_name,
    version='0.4.0',
    packages=find_packages(exclude=['test', 'test.*']),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        # the odometry methods of this package (dharma_odometry.methods.RESOURCE_TYPE)
        (
            'share/ament_index/resource_index/dharma_odometry_methods',
            [f'resource/methods/{package_name}'],
        ),
        (f'share/{package_name}', ['package.xml']),
        (f'share/{package_name}/launch', glob('launch/*.launch.py')),
        (f'share/{package_name}/config', glob('config/*.yaml')),
        (f'share/{package_name}/config/estimators', glob('config/estimators/*.yaml')),
        (f'share/{package_name}/config/presets', glob('config/presets/*.yaml')),
        (f'share/{package_name}/config/methods', glob('config/methods/*.yaml')),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='Agus Darmawan',
    maintainer_email='darmawandeveloper@gmail.com',
    description='LiDAR-inertial odometry held until still, and the odometry monitor.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'wait_still = dharma_odometry.wait_still:main',
            'odometry_monitor_node = dharma_odometry.odometry_monitor_node:main',
        ],
        'dharma.console': ['dharma_odometry = dharma_odometry.console:nodes'],
    },
)
