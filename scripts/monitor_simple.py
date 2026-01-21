#!/usr/bin/env python3
"""
Simple Telemetry Monitor for ArduPilot via MAVROS2
Only monitors available data: State and Velocity
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import TwistStamped
from mavros_msgs.msg import State
import math
import time


class SimpleTelemetryMonitor(Node):
    def __init__(self):
        super().__init__('simple_telemetry_monitor')
        
        # QoS profile for MAVROS compatibility
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        # Subscribers
        self.velocity_sub = self.create_subscription(
            TwistStamped,
            '/mavros/mavros/velocity_local',
            self.velocity_callback,
            qos_profile
        )
        
        self.state_sub = self.create_subscription(
            State,
            '/mavros/state',
            self.state_callback,
            qos_profile
        )
        
        # Data storage
        self.velocity_data = None
        self.state_data = None
        
        # Statistics
        self.velocity_count = 0
        self.state_count = 0
        self.start_time = time.time()
        
        # Timer for display (2 Hz)
        self.display_timer = self.create_timer(0.5, self.display_callback)
        
        # Counter for formatting
        self.counter = 0
        
        self.get_logger().info('📊 Simple Telemetry Monitor started')
        self.get_logger().info('📡 Monitoring: State + Velocity')
        self.print_header()
    
    def velocity_callback(self, msg):
        """Callback for velocity data"""
        self.velocity_data = msg
        self.velocity_count += 1
    
    def state_callback(self, msg):
        """Callback for state data"""
        self.state_data = msg
        self.state_count += 1
    
    def print_header(self):
        """Print header for data display"""
        print("\n" + "="*110)
        print("TELEMETRY MONITOR - State & Velocity")
        print("="*110)
        print(f"{'Time':<8} | {'Connection':<12} | {'Mode':<15} | {'Armed':<8} | {'Velocity (m/s)':<40} | {'Speed':<10}")
        print(f"{'(sec)':<8} | {'Status':<12} | {'':<15} | {'':<8} | {'Vx':>10} {'Vy':>10} {'Vz':>10} | {'(m/s)':>10}")
        print("-"*110)
    
    def display_callback(self):
        """Display current telemetry data"""
        self.counter += 1
        
        # Reprint header every 20 lines
        if self.counter % 20 == 0:
            self.print_header()
        
        # Get current time
        elapsed = time.time() - self.start_time
        
        # Connection status
        if self.state_data:
            conn_str = "✅ Connected" if self.state_data.connected else "❌ Disconnected"
            mode_str = self.state_data.mode if self.state_data.mode else "UNKNOWN"
            armed_str = "🔓 ARMED" if self.state_data.armed else "🔒 Disarmed"
        else:
            conn_str = "❌ No data"
            mode_str = "N/A"
            armed_str = "N/A"
        
        # Velocity data
        if self.velocity_data:
            vel = self.velocity_data.twist.linear
            vel_str = f"{vel.x:10.2f} {vel.y:10.2f} {vel.z:10.2f}"
            
            # Calculate speeds
            ground_speed = math.sqrt(vel.x**2 + vel.y**2)
            total_speed = math.sqrt(vel.x**2 + vel.y**2 + vel.z**2)
            speed_str = f"{total_speed:10.2f}"
        else:
            vel_str = f"{'N/A':>10} {'N/A':>10} {'N/A':>10}"
            speed_str = f"{'N/A':>10}"
            ground_speed = 0
            total_speed = 0
        
        # Print data row
        print(f"{elapsed:8.1f} | {conn_str:<12} | {mode_str:<15} | {armed_str:<8} | {vel_str} | {speed_str}")
        
        # Print additional info every 10 lines
        if self.counter % 10 == 0 and self.velocity_data:
            vel = self.velocity_data.twist.linear
            ang = self.velocity_data.twist.angular
            
            ground_speed = math.sqrt(vel.x**2 + vel.y**2)
            total_speed = math.sqrt(vel.x**2 + vel.y**2 + vel.z**2)
            
            # Calculate heading from velocity
            if ground_speed > 0.1:  # Only calculate heading if moving
                heading = math.degrees(math.atan2(vel.y, vel.x))
                if heading < 0:
                    heading += 360
                heading_str = f"{heading:.1f}°"
            else:
                heading_str = "N/A (stationary)"
            
            extra_info = [
                f"Ground speed: {ground_speed:.2f} m/s ({ground_speed * 3.6:.1f} km/h)",
                f"Heading: {heading_str}",
                f"Climb rate: {vel.z:.2f} m/s",
                f"Msgs: State={self.state_count} Vel={self.velocity_count}"
            ]
            
            print(f"         └─ {' | '.join(extra_info)}")


class DetailedSimpleMonitor(Node):
    """More detailed view with statistics"""
    
    def __init__(self):
        super().__init__('detailed_simple_monitor')
        
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        self.velocity_sub = self.create_subscription(
            TwistStamped,
            '/mavros/mavros/velocity_local',
            self.velocity_callback,
            qos_profile
        )
        
        self.state_sub = self.create_subscription(
            State,
            '/mavros/state',
            self.state_callback,
            qos_profile
        )
        
        self.velocity_data = None
        self.state_data = None
        
        # Statistics
        self.velocity_count = 0
        self.state_count = 0
        self.start_time = time.time()
        
        # Min/max tracking
        self.max_speed = 0.0
        self.max_climb_rate = 0.0
        self.min_climb_rate = 0.0
        
        self.timer = self.create_timer(1.0, self.display_detailed)
        
        self.get_logger().info('📊 Detailed Simple Monitor started')
    
    def velocity_callback(self, msg):
        self.velocity_data = msg
        self.velocity_count += 1
        
        # Update statistics
        if msg:
            vel = msg.twist.linear
            speed = math.sqrt(vel.x**2 + vel.y**2 + vel.z**2)
            self.max_speed = max(self.max_speed, speed)
            self.max_climb_rate = max(self.max_climb_rate, vel.z)
            self.min_climb_rate = min(self.min_climb_rate, vel.z)
    
    def state_callback(self, msg):
        self.state_data = msg
        self.state_count += 1
    
    def display_detailed(self):
        """Display detailed information"""
        elapsed = time.time() - self.start_time
        
        print("\n" + "="*80)
        print(f"TELEMETRY STATUS - {elapsed:.1f}s")
        print("="*80)
        
        # Connection & State
        print("\n🔌 CONNECTION & STATE:")
        if self.state_data:
            print(f"   Connected: {'✅ YES' if self.state_data.connected else '❌ NO'}")
            print(f"   Armed: {'🔓 YES' if self.state_data.armed else '🔒 NO'}")
            print(f"   Flight Mode: {self.state_data.mode}")
            print(f"   Guided: {self.state_data.guided}")
            print(f"   Manual input: {self.state_data.manual_input}")
            print(f"   System status: {self.state_data.system_status}")
            
            state_hz = self.state_count / max(1, elapsed)
            print(f"   Update rate: {state_hz:.1f} Hz ({self.state_count} messages)")
        else:
            print("   ❌ No state data received")
        
        # Velocity
        print("\n🚀 VELOCITY:")
        if self.velocity_data:
            vel = self.velocity_data.twist.linear
            ang = self.velocity_data.twist.angular
            
            print(f"   Linear velocity:")
            print(f"      X (East):  {vel.x:7.2f} m/s")
            print(f"      Y (North): {vel.y:7.2f} m/s")
            print(f"      Z (Up):    {vel.z:7.2f} m/s")
            
            # Speeds
            ground_speed = math.sqrt(vel.x**2 + vel.y**2)
            total_speed = math.sqrt(vel.x**2 + vel.y**2 + vel.z**2)
            
            print(f"   Ground speed: {ground_speed:.2f} m/s ({ground_speed * 3.6:.1f} km/h)")
            print(f"   Total speed:  {total_speed:.2f} m/s ({total_speed * 3.6:.1f} km/h)")
            print(f"   Climb rate:   {vel.z:.2f} m/s ({vel.z * 60:.0f} m/min)")
            
            # Heading
            if ground_speed > 0.1:
                heading = math.degrees(math.atan2(vel.y, vel.x))
                if heading < 0:
                    heading += 360
                
                # Cardinal direction
                directions = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"]
                direction = directions[int((heading + 22.5) % 360 // 45)]
                
                print(f"   Heading: {heading:.1f}° ({direction})")
            else:
                print(f"   Heading: N/A (speed < 0.1 m/s)")
            
            print(f"   Angular velocity (rotation rates):")
            print(f"      Roll rate:  {math.degrees(ang.x):6.2f}°/s")
            print(f"      Pitch rate: {math.degrees(ang.y):6.2f}°/s")
            print(f"      Yaw rate:   {math.degrees(ang.z):6.2f}°/s")
            
            vel_hz = self.velocity_count / max(1, elapsed)
            print(f"   Update rate: {vel_hz:.1f} Hz ({self.velocity_count} messages)")
        else:
            print("   ❌ No velocity data received")
        
        # Statistics
        print("\n📊 STATISTICS:")
        print(f"   Max speed: {self.max_speed:.2f} m/s ({self.max_speed * 3.6:.1f} km/h)")
        print(f"   Max climb rate: {self.max_climb_rate:.2f} m/s ({self.max_climb_rate * 60:.0f} m/min)")
        print(f"   Max descent rate: {abs(self.min_climb_rate):.2f} m/s ({abs(self.min_climb_rate) * 60:.0f} m/min)")
        
        print("\n" + "="*80)


def main(args=None):
    import sys
    
    rclpy.init(args=args)
    
    # Check if detailed mode requested
    detailed = '--detailed' in sys.argv or '-d' in sys.argv
    
    if detailed:
        print("Starting DETAILED Simple Monitor...")
        print("Available data: State (connection/mode/armed) + Velocity")
        print("")
        node = DetailedSimpleMonitor()
    else:
        print("Starting Simple Telemetry Monitor...")
        print("Available data: State (connection/mode/armed) + Velocity")
        print("Use --detailed or -d for more information")
        print("")
        node = SimpleTelemetryMonitor()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n\n✅ Monitor stopped")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
