from __future__ import annotations

from glob import glob

from setuptools import find_packages, setup

package_name = 'dharma_bringup'

setup(
    name=package_name,
    version='0.4.0',
    packages=find_packages(exclude=['test', 'test.*']),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
        (f'share/{package_name}/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='Agus Darmawan',
    maintainer_email='darmawandeveloper@gmail.com',
    description='The composition of the Dharma stack: one launch for every robot config folder.',
    license='Apache-2.0',
)
