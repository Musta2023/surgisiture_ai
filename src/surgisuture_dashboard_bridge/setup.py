import glob
import os
from setuptools import find_packages, setup

package_name = 'surgisuture_dashboard_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob.glob('config/*')),
        (os.path.join('share', package_name, 'launch'), glob.glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'systemd'), glob.glob('systemd/*')),
        (os.path.join('share', package_name, 'scripts'), glob.glob('scripts/*.py')),
    ],
    install_requires=[
        'setuptools',
        'pyyaml',
    ],
    zip_safe=True,
    maintainer='Mustapha Laaraj',
    maintainer_email='team@surgisuture.local',
    description='ROS 2 Jazzy bridge integrating SURGISUTURE AI with the remote FastAPI Dashboard and Digital Twin.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'dashboard_bridge_node = surgisuture_dashboard_bridge.dashboard_bridge_node:main',
        ],
    },
)
