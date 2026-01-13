from setuptools import setup
import os
from glob import glob

package_name = 'map_interface'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name, package_name + '.web'],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools', 'aiohttp'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='Map interface package',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'map_server = map_interface.map_server:main',
            'detector_stub = map_interface.detector_stub:main',
        ],
    },
)
