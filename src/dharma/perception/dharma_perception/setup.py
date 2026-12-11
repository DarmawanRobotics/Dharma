from __future__ import annotations

from glob import glob

from setuptools import find_packages, setup

package_name = 'dharma_perception'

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
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='Agus Darmawan',
    maintainer_email='darmawandeveloper@gmail.com',
    description='LiDAR obstacle sectors and safety scan, camera throttle and ArUco for fiducials.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'lidar_sector_node = dharma_perception.lidar_sector_node:main',
            'image_throttle_node = dharma_perception.image_throttle_node:main',
            'aruco_detector_node = dharma_perception.aruco_detector_node:main',
            'visibility_mask = dharma_perception.visibility_mask:main',
        ],
        'dharma.console': ['dharma_perception = dharma_perception.console:nodes'],
        'dharma_perception.inputs': [
            'pointcloud2 = dharma_perception.inputs.pointcloud2:PointCloud2Input',
            'livox_custom = dharma_perception.inputs.livox_custom:LivoxCustomInput',
            'laserscan = dharma_perception.inputs.laserscan:LaserScanInput',
        ],
    },
)
