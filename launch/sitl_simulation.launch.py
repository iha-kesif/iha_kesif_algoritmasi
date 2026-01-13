"""
Main launch file for fixed-wing UAV simulation with ArduPilot SITL
Launches Gazebo, ArduPilot SITL, MAVROS2, and ROS2 nodes
"""

import os

from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessStart
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from launch import LaunchDescription


def generate_launch_description():
    # Get package directories
    pkg_uav_control = FindPackageShare("uav_control")

    # Declare launch arguments
    world_arg = DeclareLaunchArgument(
        "world",
        default_value="ytu_world",
        description="Gazebo world file name (without .sdf extension)",
    )

    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time", default_value="true", description="Use simulation time"
    )

    headless_arg = DeclareLaunchArgument(
        "headless", default_value="false", description="Run Gazebo in headless mode"
    )

    world_name = "ytu_world"

    # Get workspace directory (assuming standard structure)
    ws_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    while not os.path.exists(os.path.join(ws_dir, "src")):
        ws_dir = os.path.dirname(ws_dir)

    # Use YTU campus world from workspace
    world_file_ytu = os.path.join(ws_dir, "worlds", f"{world_name}.sdf")
    # Keep ArduPilot HOME inside workspace so local locations.txt (ytu) is used
    home_dir = ws_dir
    model_dir = os.path.join(ws_dir, "worlds", "models")
    config_dir = os.path.join(ws_dir, "config")

    # Skycat parameters from workspace config directory
    skycat_params = os.path.join(config_dir, "skycat_tvbs.param")
    iris_params = os.path.join(config_dir, "gazebo-iris-gimbal.parm")
    # Set environment variables
    # Use workspace for all Gazebo resources (models and worlds)
    # CRITICAL: GZ_SIM_RESOURCE_PATH needs BOTH worlds/ (for world files) AND worlds/models/ (for model:// URIs)
    worlds_dir = os.path.join(ws_dir, "worlds")
    models_dir = os.path.join(worlds_dir, "models")

    # Build resource path with both directories
    gz_resource_path = f"{worlds_dir}:{models_dir}"
    existing_path = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    if existing_path:
        gz_resource_path = f"{gz_resource_path}:{existing_path}"

    os.environ["GZ_SIM_RESOURCE_PATH"] = gz_resource_path

    # Add ArduPilot plugin path
    plugin_path = "/usr/local/lib/ardupilot_gazebo"
    gz_plugin_path = os.environ.get("GZ_SIM_SYSTEM_PLUGIN_PATH", "")
    if plugin_path not in gz_plugin_path:
        os.environ["GZ_SIM_SYSTEM_PLUGIN_PATH"] = f"{plugin_path}:{gz_plugin_path}"

    # Launch Gazebo with skycat runway world from workspace
    # All models (skycat_tvbs, runway) and parameters are now in workspace
    # No external dependencies on SITL_Models
    # GZ_SIM_RESOURCE_PATH includes both worlds/ (world files) and worlds/models/ (model URIs)
    gazebo = ExecuteProcess(
        cmd=["gz", "sim", "-r", "-v", "4", world_file_ytu],
        output="screen",
        shell=False,
        additional_env={
            "GZ_SIM_RESOURCE_PATH": gz_resource_path,
            "GZ_SIM_SYSTEM_PLUGIN_PATH": f"{plugin_path}:/usr/lib/x86_64-linux-gnu",
        },
    )

    gazebo_headless = ExecuteProcess(
        cmd=["gz", "sim", "-r", "-v", "4", "-s", "--headless-rendering", world_file_ytu],
        output="screen",
        shell=False,
        additional_env={
            "GZ_SIM_RESOURCE_PATH": gz_resource_path,
            "GZ_SIM_SYSTEM_PLUGIN_PATH": f"{plugin_path}:/usr/lib/x86_64-linux-gnu",
        },
    )

    # Launch ArduPilot SITL with delay
    # CRITICAL: Use --model JSON for skycat_tvbs (matches manual command)
    # Model and parameters are from workspace (no external dependencies)
    # Connection: Only QGroundControl on UDP 14551
    # Wait 8 seconds for Gazebo to load world and initialize model plugins
    ardupilot_sitl = TimerAction(
        period=6.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    "sim_vehicle.py",
                    "-D",
                    "-v",
                    "ArduCopter",
                    "-f",
                    "JSON",
                    "-L",
                    "YTU",
                    f"--add-param-file={iris_params}",
                    "--out",
                    "127.0.0.1:14555",  # MAVROS connection
                ],
                output="screen",
                shell=False,
                additional_env={"HOME": home_dir, "PATH": os.environ.get("PATH", "")},
            )
        ],
    )

    # Launch MAVROS2 (delayed to allow ArduPilot SITL to initialize)
    # Use ExecuteProcess instead of Node to avoid ROS2 Jazzy plugin conflicts
    # Running as separate process prevents "invalid allocator" crashes
    mavros_config = os.path.join(config_dir, "mavros_minimal.yaml")

    mavros = TimerAction(
        period=4.0,  # Wait 30 seconds: 4s (Gazebo) + 26s (ArduPilot init)
        actions=[
            ExecuteProcess(
                cmd=[
                    "ros2", "run", "mavros", "mavros_node",
                    "--ros-args",
                    "--params-file", mavros_config,
                ],
                output="screen",
                shell=False,
            )
        ],
    )

    # Launch flight controller node (delayed AFTER MAVROS fully initializes)
    # IMPORTANT: MAVROS needs ~15s after start to connect and initialize plugins
    # Timeline: MAVROS starts at 30s, connects ~35-40s, command plugin ready ~50s
    flight_controller = TimerAction(
        period=1.0,  # Wait 50 seconds: 30s (MAVROS start) + 20s (connection + plugin init)
        actions=[
            Node(
                package="uav_control",
                executable="flight_controller",
                name="flight_controller",
                output="screen",
                parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
            )
        ],
    )

    # Gimbal camera bridge - Bridge Gazebo gimbal camera to ROS2
    # Camera topic: /world/runway/model/skycat_tvbs/model/gimbal/link/pitch_link/sensor/camera/image
    gimbal_camera_bridge = TimerAction(
        period=1.0,  # Start after Gazebo loads (10s)
        actions=[
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="gimbal_camera_bridge",
                output="screen",
                arguments=[
                    "/world/runway/model/skycat_tvbs/model/gimbal/link/pitch_link/sensor/camera/image@sensor_msgs/msg/Image[gz.msgs.Image",
                    "/world/runway/model/skycat_tvbs/model/gimbal/link/pitch_link/sensor/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
                ],
                remappings=[
                    (
                        "/world/runway/model/skycat_tvbs/model/gimbal/link/pitch_link/sensor/camera/image",
                        "/gimbal/camera/image",
                    ),
                    (
                        "/world/runway/model/skycat_tvbs/model/gimbal/link/pitch_link/sensor/camera/camera_info",
                        "/gimbal/camera/camera_info",
                    ),
                ],
            )
        ],
    )

    # gz topic -t /world/ytu_world/model/iris_with_gimbal/model/gimbal/link/pitch_link/sensor/camera/image/enable_streaming
    gimbal_camera_bridge_iris = TimerAction(
        period=1.0,  # Start after Gazebo loads (10s)
        actions=[
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="gimbal_camera_bridge_iris",
                output="screen",
                arguments=[
                    f"/world/{world_name}/model/iris_with_gimbal/model/gimbal/link/pitch_link/sensor/camera/image@sensor_msgs/msg/Image[gz.msgs.Image",
                    f"/world/{world_name}/model/iris_with_gimbal/model/gimbal/link/pitch_link/sensor/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
                ],
                remappings=[
                    (
                        f"/world/{world_name}/model/iris_with_gimbal/model/gimbal/link/pitch_link/sensor/camera/image",
                        "/gimbal/camera/image",
                    ),
                    (
                        f"/world/{world_name}/model/iris_with_gimbal/model/gimbal/link/pitch_link/sensor/camera/camera_info",
                        "/gimbal/camera/camera_info",
                    ),
                ],
            )
        ],
    )

    # Enable gimbal camera streaming
    enable_camera = TimerAction(
        period=1.0,  # Wait for Gazebo and bridge to be ready
        actions=[
            ExecuteProcess(
                cmd=[
                    "gz",
                    "topic",
                    "-t",
                    "/world/runway/model/skycat_tvbs/model/gimbal/link/pitch_link/sensor/camera/image/enable_streaming",
                    "-m",
                    "gz.msgs.Boolean",
                    "-p",
                    "data: 1",
                ],
                output="screen",
                shell=False,
            )
        ],
    )

    # Enable gimbal camera streaming for iris
    enable_camera_iris = TimerAction(
        period=1.0,  # Wait for Gazebo and bridge to be ready
        actions=[
            ExecuteProcess(
                cmd=[
                    "gz",
                    "topic",
                    "-t",
                    f"/world/{world_name}/model/iris_with_gimbal/model/gimbal/link/pitch_link/sensor/camera/image/enable_streaming",
                    "-m",
                    "gz.msgs.Boolean",
                    "-p",
                    "data: 1",
                ],
                output="screen",
                shell=False,
            )
        ],
    )

    # Gimbal control bridge - Bridge ROS2 gimbal commands to Gazebo
    # This enables controlling the gimbal from the web interface
    gimbal_control_bridge = TimerAction(
        period=1.0,
        actions=[
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="gimbal_control_bridge",
                output="screen",
                arguments=[
                    "/gimbal/cmd_pitch@std_msgs/msg/Float64]gz.msgs.Double",
                    "/gimbal/cmd_yaw@std_msgs/msg/Float64]gz.msgs.Double",
                    "/gimbal/cmd_roll@std_msgs/msg/Float64]gz.msgs.Double",
                ],
            )
        ],
    )

    # Spawn cars in the world for detection training
    # PERFORMANCE: Reduced count from 20 to 10 for better simulation performance
    # Use --cluster-mode and --road-align for more realistic placement
    scripts_dir = os.path.join(ws_dir, "scripts")
    spawn_cars = TimerAction(
        period=5.0,  # Wait for Gazebo world to fully load
        actions=[
            ExecuteProcess(
                cmd=[
                    "python3",
                    os.path.join(scripts_dir, "spawn_cars.py"),
                    "--world",
                    world_name,
                    "--count",
                    "20",  # Reduced from 20 for better performance
                    "--road-align",    # Align cars to road axes
                    "--random-tilt",   # Add slight tilts for realism
                ],
                output="screen",
                shell=False,
            )
        ],
    )

    # Spawn vegetation (trees and bushes) for realistic environment
    # PERFORMANCE: Reduced count from 50 to 30 for better simulation performance
    spawn_vegetation = TimerAction(
        period=15.0,  # Wait for Gazebo and cars to spawn
        actions=[
            ExecuteProcess(
                cmd=[
                    "python3",
                    os.path.join(scripts_dir, "spawn_vegetation.py"),
                    "--world",
                    world_name,
                    "--count",
                    "30",  # Reduced from 50 for better performance
                    "--area",
                    "600",
                ],
                output="screen",
                shell=False,
            )
        ],
    )

    # Video Stream Detector - YOLO-based vehicle detection
    # Receives video from GStreamer UDP stream (port 5600) or ROS2 camera topic
    # Uses gimbal_camera_bridge_iris which bridges iris gimbal camera to /gimbal/camera/image
    # Integrates with MAVROS for flight status and publishes detection results
    # NOTE: show_display=False because OpenCV GUI doesn't work properly when launched from ROS2 launch
    # Use rqt_image_view or the detection_image_viewer node below to view the video
    video_stream_detector = TimerAction(
        period=30.0,  # Wait for MAVROS to be fully initialized
        actions=[
            Node(
                package="uav_control",
                executable="video_stream_detector",
                name="video_stream_detector",
                output="screen",
                parameters=[
                    {"use_sim_time": LaunchConfiguration("use_sim_time")},
                    {"udp_port": 5600},
                    {"confidence_threshold": 0.5},
                    {"model_path": "yolov11n.pt"},
                    {"show_display": True},  # Disabled - use rqt_image_view instead
                    {
                        "use_ros_camera": True
                    },  # Use ROS2 camera from gimbal_camera_bridge_iris
                    {"ros_camera_topic": "/gimbal/camera/image"},
                    {"window_width": 1280},
                    {"window_height": 720},
                ],
            )
        ],
    )

    # Image viewer for detection results
    # NOTE: rqt_image_view doesn't work due to pyenv Python version mismatch
    # Run detection_viewer.py manually in a separate terminal:
    #   source install/setup.zsh && python3 scripts/detection_viewer.py

    # Map Interface - Web-based mission planning and detection visualization
    # Provides:
    # - Real-time drone position display on map
    # - Takeoff and mission commands via web interface
    # - Mission area selection and drawing tools
    # - Detection results visualization on map
    # Access the web interface at http://localhost:8080/
    map_interface = TimerAction(
        period=1.0,  # Wait for MAVROS to be fully initialized (starts at 30s, ready at ~40s)
        actions=[
            Node(
                package="map_interface",
                executable="map_server",
                name="map_server",
                output="screen",
                parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
            )
        ],
    )

    uav_control_node = Node(
        package='uav_control',
        executable='uav_control',
        name='uav_control',
        output='screen'
    )
    

    return LaunchDescription(
        [
            world_arg,
            use_sim_time_arg,
            headless_arg,
            gazebo,
            ardupilot_sitl,
            mavros,
            # flight_controller,
            enable_camera_iris,
            gimbal_camera_bridge_iris,
            gimbal_control_bridge,
            spawn_cars,
            spawn_vegetation,
            map_interface,
            # video_stream_detector,
            uav_control_node,
        ]
    )
