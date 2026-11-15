from __future__ import annotations

from glob import glob

from setuptools import find_packages, setup

package_name = 'dharma_health'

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
    description='Typed robot health (HealthStatus with a speed scale) and diagnostics.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'health_monitor_node = dharma_health.health_monitor_node:main',
        ],
        'dharma.console': ['dharma_health = dharma_health.console:nodes'],
    },
)
