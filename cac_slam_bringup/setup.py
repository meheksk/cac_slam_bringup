from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'cac_slam_bringup'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml']),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py'),
        ),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mehek',
    maintainer_email='mehek@todo.todo',
    description='CAC 2027 RTAB-Map SLAM and sensor integration bringup',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mock_rover_sensors = cac_slam_bringup.mock_rover_sensors:main',
            'crater_costmap_bridge = cac_slam_bringup.crater_costmap_bridge:main',
            'arena_scan_filter = cac_slam_bringup.arena_scan_filter:main',
        ],
    },
)
