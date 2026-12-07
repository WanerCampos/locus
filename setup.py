from setuptools import find_packages, setup

import os
from glob import glob

package_name = 'locus'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='waner',
    maintainer_email='waner.campos@hotmail.com',
    description='Autonomous exploration and traversability recognition in Gazebo with ROS 2',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'frontier_explorer = locus.frontier_explorer:main',
            'reactive_explorer = locus.reactive_explorer:main',
            'cmd_vel_relay = locus.cmd_vel_relay:main',
        ],
    },
)
