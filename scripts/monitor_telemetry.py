#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, qos_profile_sensor_data
from sensor_msgs.msg import BatteryState
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from mavros_msgs.msg import State
import math


def quaternion_to_euler(quat):
    """
    Convert quaternion to Euler angles (roll, pitch, yaw)
    Returns angles in degrees
    """
    # Extract quaternion components
    x, y, z, w = quat.x, quat.y, quat.z, quat.w
    
    # Roll (x-axis rotation)
    sinr_cosp = 2 * (w * x + y * z)
    cosr_cosp = 1 - 2 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    
    # Pitch (y-axis rotation)
    sinp = 2 * (w * y - z * x)
    if abs(sinp) >= 1:
        pitch = math.copysign(math.pi / 2, sinp)  # Use 90 degrees if out of range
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


class GPSOrientationMonitor(Node):
    def __init__(self):
        super().__init__('gps_orientation_monitor')
        
        # QoS profile for MAVROS compatibility
        qos_profile = QoSProfile(
            depth=qos_profile_sensor_data.depth,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=qos_profile_sensor_data.durability,
            history=HistoryPolicy.KEEP_LAST
        )
        
        # Subscribers - using working topics
        self.pose_sub = self.create_subscription(
            PoseStamped,
            '/mavros/local_position/pose',
            self.pose_callback,
            qos_profile
        )
        
        self.odom_sub = self.create_subscription(
            Odometry,
            '/mavros/local_position/odom',
            self.odom_callback,
            qos_profile
        )
        
        self.velocity_sub = self.create_subscription(
            TwistStamped,
            '/mavros/local_position/velocity_local',
            self.velocity_callback,
            qos_profile
        )
        
        self.battery_sub = self.create_subscription(
            BatteryState,
            '/mavros/battery',
            self.battery_callback,
            qos_profile
        )
        
        # Data storage
        self.pose_data = None
        self.odom_data = None
        self.velocity_data = None
        self.battery_data = None
        
        # Statistics
        self.pose_count = 0
        self.odom_count = 0
        self.velocity_count = 0
        self.battery_count = 0
        
        # Timer for display (2 Hz)
        self.display_timer = self.create_timer(0.5, self.display_callback)
        
        # Counter for formatting
        self.counter = 0
        
        self.get_logger().info('📊 Telemetry Monitor started')
        self.get_logger().info('📡 Using: pose, odom, velocity, battery')
        self.print_header()
    
    def pose_callback(self, msg):
        """Callback for pose data (orientation + position)"""
        self.pose_data = msg
        self.pose_count += 1
    
    def odom_callback(self, msg):
        """Callback for odometry data"""
        self.odom_data = msg
        self.odom_count += 1
    
    def velocity_callback(self, msg):
        """Callback for velocity data"""
        self.velocity_data = msg
        self.velocity_count += 1
    
    def battery_callback(self, msg):
        """Callback for battery data"""
        self.battery_data = msg
        self.battery_count += 1
    
    def print_header(self):
        """Print header for data display"""
        print("\n" + "="*130)
        print("TELEMETRY MONITOR - Position, Orientation, Velocity, Battery")
        print("="*130)
        print(f"{'Time':<8} | {'Position (m)':<35} | {'Orientation (deg)':<35} | {'Speed':<15} | {'Battery':<15}")
        print(f"{'(sec)':<8} | {'X':>10} {'Y':>10} {'Z':>10} | {'Roll':>10} {'Pitch':>10} {'Yaw':>10} | {'(m/s)':>15} | {'Volt':>7} {'%':>6}")
        print("-"*130)
    
    def display_callback(self):
        """Display current telemetry data"""
        self.counter += 1
        
        # Reprint header every 20 lines
        if self.counter % 20 == 0:
            self.print_header()
        
        # Get current time
        current_time = self.get_clock().now().nanoseconds / 1e9
        
        # Format position data (from pose or odom)
        if self.pose_data:
            pos = self.pose_data.pose.position
            pos_str = f"{pos.x:10.2f} {pos.y:10.2f} {pos.z:10.2f}"
        elif self.odom_data:
            pos = self.odom_data.pose.pose.position
            pos_str = f"{pos.x:10.2f} {pos.y:10.2f} {pos.z:10.2f}"
        else:
            pos_str = f"{'N/A':>10} {'N/A':>10} {'N/A':>10}"
        
        # Format orientation data
        if self.pose_data:
            quat = self.pose_data.pose.orientation
            roll, pitch, yaw = quaternion_to_euler(quat)
            orient_str = f"{roll:10.2f} {pitch:10.2f} {yaw:10.2f}"
        elif self.odom_data:
            quat = self.odom_data.pose.pose.orientation
            roll, pitch, yaw = quaternion_to_euler(quat)
            orient_str = f"{roll:10.2f} {pitch:10.2f} {yaw:10.2f}"
        else:
            orient_str = f"{'N/A':>10} {'N/A':>10} {'N/A':>10}"
        
        # Format velocity data
        if self.velocity_data:
            vel = self.velocity_data.twist.linear
            speed = math.sqrt(vel.x**2 + vel.y**2 + vel.z**2)
            speed_str = f"{speed:15.2f}"
        elif self.odom_data:
            vel = self.odom_data.twist.twist.linear
            speed = math.sqrt(vel.x**2 + vel.y**2 + vel.z**2)
            speed_str = f"{speed:15.2f}"
        else:
            speed_str = f"{'N/A':>15}"
        
        # Format battery data
        if self.battery_data:
            voltage = self.battery_data.voltage
            percent = self.battery_data.percentage * 100 if self.battery_data.percentage >= 0 else -1
            if percent >= 0:
                battery_str = f"{voltage:7.2f} {percent:5.1f}%"
            else:
                battery_str = f"{voltage:7.2f} {'N/A':>6}"
        else:
            battery_str = f"{'N/A':>7} {'N/A':>6}"
        
        # Print data row
        print(f"{current_time:8.1f} | {pos_str} | {orient_str} | {speed_str} | {battery_str}")
        
        # Print additional info every 10 lines
        if self.counter % 10 == 0:
            extra_info = []
            
            if self.velocity_data:
                vel = self.velocity_data.twist.linear
                ground_speed = math.sqrt(vel.x**2 + vel.y**2)
                extra_info.append(f"Ground: {ground_speed:.2f} m/s")
                extra_info.append(f"Climb: {vel.z:.2f} m/s")
            
            if self.battery_data and self.battery_data.current > 0:
                extra_info.append(f"Current: {self.battery_data.current:.2f}A")
            
            extra_info.append(f"Msgs: pose={self.pose_count} odom={self.odom_count} vel={self.velocity_count} bat={self.battery_count}")
            
            if extra_info:
                print(f"         └─ {' | '.join(extra_info)}")


class DetailedTelemetryMonitor(Node):
    """More detailed monitor with full telemetry information"""
    
    def __init__(self):
        super().__init__('detailed_telemetry_monitor')
        
        qos_profile = QoSProfile(
            depth=qos_profile_sensor_data.depth,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=qos_profile_sensor_data.durability,
            history=HistoryPolicy.KEEP_LAST
        )
        
        # Subscribers - using working topics
        self.pose_sub = self.create_subscription(
            PoseStamped,
            '/mavros/local_position/pose',
            self.pose_callback,
            qos_profile
        )
        
        self.odom_sub = self.create_subscription(
            Odometry,
            '/mavros/local_position/odom',
            self.odom_callback,
            qos_profile
        )
        
        self.velocity_sub = self.create_subscription(
            TwistStamped,
            '/mavros/local_position/velocity_local',
            self.velocity_callback,
            qos_profile
        )
        
        self.battery_sub = self.create_subscription(
            BatteryState,
            '/mavros/battery',
            self.battery_callback,
            qos_profile
        )
        
        # Data storage
        self.pose_data = None
        self.odom_data = None
        self.velocity_data = None
        self.battery_data = None
        
        # Statistics
        self.pose_count = 0
        self.odom_count = 0
        self.velocity_count = 0
        self.battery_count = 0
        
        # Timer (1 Hz for detailed view)
        self.timer = self.create_timer(1.0, self.display_detailed)
        
        self.get_logger().info('📊 Detailed Telemetry Monitor started')
    
    def pose_callback(self, msg):
        self.pose_data = msg
        self.pose_count += 1
    
    def odom_callback(self, msg):
        self.odom_data = msg
        self.odom_count += 1
    
    def velocity_callback(self, msg):
        self.velocity_data = msg
        self.velocity_count += 1
    
    def battery_callback(self, msg):
        self.battery_data = msg
        self.battery_count += 1
    
    def display_detailed(self):
        """Display detailed telemetry information"""
        print("\n" + "="*90)
        print(f"DETAILED TELEMETRY - {self.get_clock().now().nanoseconds / 1e9:.1f}s")
        print("="*90)
        
        # Battery information
        print("\n� BATTERY:")
        if self.battery_data:
            print(f"   Voltage: {self.battery_data.voltage:.2f} V")
            if self.battery_data.percentage >= 0:
                print(f"   Charge: {self.battery_data.percentage * 100:.1f} %")
            if self.battery_data.current > 0:
                print(f"   Current: {self.battery_data.current:.2f} A")
                print(f"   Power: {self.battery_data.voltage * self.battery_data.current:.1f} W")
            print(f"   Messages received: {self.battery_count} (~{self.battery_count // max(1, int(self.get_clock().now().nanoseconds / 1e9))} Hz)")
        else:
            print("   ❌ No battery data")
        
        # Orientation information
        print("\n✈️  ORIENTATION (Attitude):")
        if self.pose_data or self.odom_data:
            if self.pose_data:
                quat = self.pose_data.pose.orientation
            else:
                quat = self.odom_data.pose.pose.orientation
                
            roll, pitch, yaw = quaternion_to_euler(quat)
            
            print(f"   Roll:  {roll:7.2f}° (left/right tilt)")
            print(f"   Pitch: {pitch:7.2f}° (nose up/down)")
            print(f"   Yaw:   {yaw:7.2f}° (compass heading)")
            
            # Cardinal direction
            if yaw < 22.5 or yaw >= 337.5:
                direction = "N"
            elif 22.5 <= yaw < 67.5:
                direction = "NE"
            elif 67.5 <= yaw < 112.5:
                direction = "E"
            elif 112.5 <= yaw < 157.5:
                direction = "SE"
            elif 157.5 <= yaw < 202.5:
                direction = "S"
            elif 202.5 <= yaw < 247.5:
                direction = "SW"
            elif 247.5 <= yaw < 292.5:
                direction = "W"
            else:
                direction = "NW"
            
            print(f"   Heading: {direction} ({yaw:.0f}°)")
            
            # Quaternion (for reference)
            print(f"   Quaternion: [{quat.w:.3f}, {quat.x:.3f}, {quat.y:.3f}, {quat.z:.3f}]")
            print(f"   Messages received: {self.pose_count} pose, {self.odom_count} odom")
        else:
            print("   ❌ No orientation data")
        
        # Position (local frame)
        print("\n📍 POSITION (Local Frame):")
        if self.pose_data or self.odom_data:
            if self.pose_data:
                pos = self.pose_data.pose.position
            else:
                pos = self.odom_data.pose.pose.position
                
            print(f"   X: {pos.x:8.2f} m (East)")
            print(f"   Y: {pos.y:8.2f} m (North)")
            print(f"   Z: {pos.z:8.2f} m (Up)")
            
            # Distance from origin
            dist = math.sqrt(pos.x**2 + pos.y**2)
            print(f"   Horizontal distance from origin: {dist:.2f} m")
            print(f"   Altitude above origin: {pos.z:.2f} m")
        else:
            print("   ❌ No position data")
        
        # Velocity information
        print("\n🚀 VELOCITY:")
        if self.velocity_data or self.odom_data:
            if self.velocity_data:
                vel_lin = self.velocity_data.twist.linear
                vel_ang = self.velocity_data.twist.angular
            else:
                vel_lin = self.odom_data.twist.twist.linear
                vel_ang = self.odom_data.twist.twist.angular
            
            print(f"   Linear velocity:")
            print(f"      X: {vel_lin.x:7.2f} m/s (East)")
            print(f"      Y: {vel_lin.y:7.2f} m/s (North)")
            print(f"      Z: {vel_lin.z:7.2f} m/s (Up)")
            
            # Ground speed and total speed
            ground_speed = math.sqrt(vel_lin.x**2 + vel_lin.y**2)
            total_speed = math.sqrt(vel_lin.x**2 + vel_lin.y**2 + vel_lin.z**2)
            print(f"   Ground speed: {ground_speed:.2f} m/s ({ground_speed * 3.6:.1f} km/h)")
            print(f"   Total speed:  {total_speed:.2f} m/s ({total_speed * 3.6:.1f} km/h)")
            print(f"   Climb rate:   {vel_lin.z:.2f} m/s ({vel_lin.z * 60:.0f} m/min)")
            
            # Angular velocity (rotation rates)
            print(f"   Angular velocity:")
            print(f"      Roll rate:  {math.degrees(vel_ang.x):6.2f}°/s")
            print(f"      Pitch rate: {math.degrees(vel_ang.y):6.2f}°/s")
            print(f"      Yaw rate:   {math.degrees(vel_ang.z):6.2f}°/s")
            
            print(f"   Messages received: {self.velocity_count} velocity")
        else:
            print("   ❌ No velocity data")
        
        print("\n" + "="*90)


def main(args=None):
    import sys
    
    rclpy.init(args=args)
    
    # Check if detailed mode requested
    detailed = '--detailed' in sys.argv or '-d' in sys.argv
    
    if detailed:
        print("Starting DETAILED Telemetry Monitor...")
        print("Topics: /mavros/local_position/pose, /mavros/local_position/odom, /mavros/local_position/velocity_local, /mavros/battery")
        print("")
        node = DetailedTelemetryMonitor()
    else:
        print("Starting Telemetry Monitor (use --detailed for more info)...")
        print("Topics: /mavros/local_position/pose, /mavros/local_position/odom, /mavros/local_position/velocity_local, /mavros/battery")
        print("")
        node = GPSOrientationMonitor()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n\n✅ Monitor stopped")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
