from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'surgisuture_learning'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='SURGISUTURE AI Team',
    maintainer_email='team@surgisuture.local',
    description='Synchronized episode recording and LeRobot/ACT/Diffusion Policy dataset pipeline for SURGISUTURE AI.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'episode_recorder_node = surgisuture_learning.episode_recorder_node:main',
        ],
    },
)
