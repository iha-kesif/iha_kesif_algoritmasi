from setuptools import setup
import os
from glob import glob

package_name = 'uav_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='Fixed-wing UAV control package for ArduPilot SITL',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'flight_controller = uav_control.flight_controller:main',
            'waypoint_navigator = uav_control.waypoint_navigator:main',
            'mission_executor = uav_control.mission_executor:main',
            'video_stream_detector = uav_control.video_stream_detector:main',
            'uav_control = uav_control.uav_control:main',
        ],
    },
)
