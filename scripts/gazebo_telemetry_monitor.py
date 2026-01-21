#!/usr/bin/env python3
"""
Telemetry monitor that reads directly from Gazebo topics
Bypasses MAVROS and gets data straight from simulation
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Imu
from ros_gz_interfaces.msg import EntityWrench
import math


def quaternion_to_euler(quat):
    """
    Convert quaternion to Euler angles (roll, pitch, yaw)
    Returns angles in degrees
    """
    # Extract quaternion components (x, y, z, w)
    x, y, z, w = quat.x, quat.y, quat.z, quat.w
    
    # Roll (x-axis rotation)
    sinr_cosp = 2 * (w * x + y * z)
    cosr_cosp = 1 - 2 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    
    # Pitch (y-axis rotation)
    sinp = 2 * (w * y - z * x)
    if abs(sinp) >= 1:
        pitch = math.copysign(math.pi / 2, sinp)
    else:
        pitch = math.asin(sinp)
    
    # Yaw (z-axis rotation)
    siny_cosp = 2 * (w * z + x * y)
    cosy_cosp = 1 - 2 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    
    # Convert to degrees
    roll_deg = math.degrees(roll)
    pitch_deg = math.degrees(pitch)
    yaw_deg = math.degrees(yaw)
    
    # Normalize yaw to 0-360
    if yaw_deg < 0:
        yaw_deg += 360
    
    return roll_deg, pitch_deg, yaw_deg


class GazeboTelemetryMonitor(Node):
    def __init__(self):
        super().__init__('gazebo_telemetry_monitor')
        
        # QoS for Gazebo bridge topics
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        # Subscribe to IMU (bridged from Gazebo)
        self.imu_sub = self.create_subscription(
            Imu,
            '/imu',  # Will be remapped from Gazebo topic
            self.imu_callback,
            qos_profile
        )
        
        # Data storage
        self.imu_data = None
        self.imu_count = 0
        
        # Timer for display (2 Hz)
        self.display_timer = self.create_timer(0.5, self.display_callback)
        self.counter = 0
        
        self.get_logger().info('📊 Gazebo Telemetry Monitor started')
        self.get_logger().info('📡 Reading from Gazebo bridge: /imu')
        self.print_header()
    
    def imu_callback(self, msg):
        """Callback for IMU data from Gazebo"""
        self.imu_data = msg
        self.imu_count += 1
    
    def print_header(self):
        """Print header for data display"""
        print("\n" + "="*120)
        print("GAZEBO TELEMETRY MONITOR - IMU Orientation & Angular Velocity")
        print("="*120)
        print(f"{'Time':<8} | {'Orientation (deg)':<35} | {'Angular Vel (deg/s)':<35} | {'Linear Accel (m/s²)':<25}")
        print(f"{'(sec)':<8} | {'Roll':>10} {'Pitch':>10} {'Yaw':>10} | {'X':>10} {'Y':>10} {'Z':>10} | {'X':>7} {'Y':>7} {'Z':>7}")
        print("-"*120)
    
    def display_callback(self):
        """Display current telemetry data"""
        self.counter += 1
        
        # Reprint header every 20 lines
        if self.counter % 20 == 0:
            self.print_header()
        
        # Get current time
        current_time = self.get_clock().now().nanoseconds / 1e9
        
        if self.imu_data:
            # Orientation
            quat = self.imu_data.orientation
            roll, pitch, yaw = quaternion_to_euler(quat)
            orient_str = f"{roll:10.2f} {pitch:10.2f} {yaw:10.2f}"
            
            # Angular velocity (rad/s to deg/s)
            ang_vel = self.imu_data.angular_velocity
            ang_vel_str = f"{math.degrees(ang_vel.x):10.2f} {math.degrees(ang_vel.y):10.2f} {math.degrees(ang_vel.z):10.2f}"
            
            # Linear acceleration
            lin_acc = self.imu_data.linear_acceleration
            lin_acc_str = f"{lin_acc.x:7.2f} {lin_acc.y:7.2f} {lin_acc.z:7.2f}"
        else:
            orient_str = f"{'N/A':>10} {'N/A':>10} {'N/A':>10}"
            ang_vel_str = f"{'N/A':>10} {'N/A':>10} {'N/A':>10}"
            lin_acc_str = f"{'N/A':>7} {'N/A':>7} {'N/A':>7}"
        
        # Print data row
        print(f"{current_time:8.1f} | {orient_str} | {ang_vel_str} | {lin_acc_str}")
        
        # Print stats every 10 lines
        if self.counter % 10 == 0 and self.imu_data:
            print(f"         └─ IMU messages: {self.imu_count} (~{self.imu_count // max(1, int(current_time))} Hz)")


def main(args=None):
    rclpy.init(args=args)
    
    print("Starting Gazebo Telemetry Monitor...")
    print("Reading IMU data from Gazebo bridge (topic: /imu)")
    print("Make sure to run the Gazebo bridge:")
    print("  ros2 run ros_gz_bridge parameter_bridge /world/ytu_world/model/iris_with_gimbal/model/iris_with_standoffs/link/imu_link/sensor/imu_sensor/imu@sensor_msgs/msg/Imu[gz.msgs.IMU --ros-args -r /world/ytu_world/model/iris_with_gimbal/model/iris_with_standoffs/link/imu_link/sensor/imu_sensor/imu:=/imu")
    print("")
    
    node = GazeboTelemetryMonitor()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n\n✅ Monitor stopped")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
