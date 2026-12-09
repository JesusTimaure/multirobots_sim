import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'vins_px4'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'octomap_map'), glob('octomap_map/*.bt')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='multirobots',
    maintainer_email='timaurejesusm@gmail.com',
    description='Package for the integration of VINS in the simulation pipeline',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'alignment_node = vins_px4.alignment_node:main',
            'bridge_node = vins_px4.bridge_node:main',
            'odom2path_node = vins_px4.odom2path_node:main',
            'path_planner_node = vins_px4.path_planner_node:main',
            'reading_tau = vins_px4.reading_tau:main',
            'traj_gen_offboard_node = vins_px4.traj_gen_offboard_node:main',
            'test_calibration_tau = vins_px4.test_calibration_tau:main',
            'cbfqp_timer_node = vins_px4.cbfqp_timer_node:main',
            'gps_noise_node = vins_px4.gps_noise_node:main',
        ],
    },
)
