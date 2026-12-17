import glob
import os
from setuptools import find_packages, setup

package_name = 'surgisuture_vision_remote'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), [p for p in glob.glob('config/*') if os.path.isfile(p)]),
        (os.path.join('share', package_name, 'launch'), glob.glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'spark_adapter'), [p for p in glob.glob('spark_adapter/*') if os.path.isfile(p)]),
    ],
    install_requires=['setuptools', 'pyyaml'],
    zip_safe=True,
    maintainer='Mustapha Laaraj',
    maintainer_email='team@surgisuture.local',
    description='Remote Vision AI ROS 2 client for NVIDIA Spark inference over Tailscale.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'remote_vision_node = surgisuture_vision_remote.remote_vision_node:main',
        ],
    },
)
