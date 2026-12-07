from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'surgisuture_mission'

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
    description='20-state supervised suturing mission FSM for SURGISUTURE AI.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mission_fsm_node = surgisuture_mission.mission_fsm_node:main',
        ],
    },
)
