"""dharma_gz: the S10 in Gazebo Sim with the stack of the robot."""

from __future__ import annotations

from glob import glob

from setuptools import find_packages, setup

PACKAGE = 'dharma_gz'

setup(
    name=PACKAGE,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{PACKAGE}']),
        (f'share/{PACKAGE}', ['package.xml']),
        (f'share/{PACKAGE}/launch', glob('launch/*.py')),
        (f'share/{PACKAGE}/config', glob('config/*.yaml')),
        (f'share/{PACKAGE}/worlds', glob('worlds/*.sdf')),
        (f'share/{PACKAGE}/models/s10', glob('models/s10/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='agus-darmawan',
    maintainer_email='darmawandeveloper@gmail.com',
    description='The S10 in Gazebo Sim with the stack of the robot.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'cloud_merge_node = dharma_gz.cloud_merge_node:main',
            's10_shim_node = dharma_gz.s10_shim_node:main',
            'scenario_node = dharma_gz.scenario_node:main',
            'trial = dharma_gz.trial_node:main',
        ],
    },
)
