from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    ld = LaunchDescription()

    map_server = Node(
        package='map_interface',
        executable='map_server',
        name='map_server'
    )

    detector = Node(
        package='map_interface',
        executable='detector_stub',
        name='detector_stub'
    )

    ld.add_action(map_server)
    ld.add_action(detector)

    return ld
