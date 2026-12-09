from __future__ import annotations

from glob import glob

from setuptools import find_packages, setup

package_name = 'dharma_neupan'

setup(
    name=package_name,
    version='0.4.0',
    packages=find_packages(exclude=['test', 'test.*']),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml', 'README.md']),
        (f'share/{package_name}/models', glob('models/*.pth') + glob('models/*.json')),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='Agus Darmawan',
    maintainer_email='darmawandeveloper@gmail.com',
    description='NeuPAN as the path controller neupan of the Dharma path follower.',
    license='Apache-2.0',
    entry_points={
        'dharma.controllers': ['neupan = dharma_neupan.controller:NeuPANController'],
    },
)
