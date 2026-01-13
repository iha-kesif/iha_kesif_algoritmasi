from setuptools import setup
import os
from glob import glob

package_name = 'camera_streaming'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='uav_operator',
    maintainer_email='operator@example.com',
    description='Camera streaming and bridge for UAV simulation',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'camera_bridge = camera_streaming.camera_bridge_node:main',
            'camera_viewer = camera_streaming.camera_viewer_node:main',
        ],
    },
)
