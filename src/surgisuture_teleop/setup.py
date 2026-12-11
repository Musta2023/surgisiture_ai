import glob
import os
from setuptools import find_packages, setup

package_name = 'surgisuture_teleop'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob.glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob.glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools', 'pyserial'],
    zip_safe=True,
    maintainer='SURGISUTURE AI Team',
    maintainer_email='team@surgisuture.local',
    description='Master-Slave teleoperation pipeline and ESP32 USB serial Gazebo bridge for SURGISUTURE AI.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'master_slave_teleop_node = surgisuture_teleop.master_slave_teleop_node:main',
            'master_teleop_node = surgisuture_teleop.master_teleop_node:main',
            'teleop_calibrate_axes = surgisuture_teleop.teleop_calibrate_axes:main',
            'teleop_benchmark = surgisuture_teleop.teleop_benchmark:main',
        ],
    },
)
