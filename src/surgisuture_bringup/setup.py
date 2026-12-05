from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'surgisuture_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'config', 'dds'), glob('config/dds/*.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='SURGISUTURE AI Team',
    maintainer_email='team@surgisuture.local',
    description='System bringup, launch files, and Jetson diagnostics for SURGISUTURE AI.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'system_diagnostics_node = surgisuture_bringup.system_diagnostics_node:main',
        ],
    },
)
