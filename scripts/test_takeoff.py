#!/usr/bin/env python3
"""
Simple takeoff test for fixed-wing UAV
Demonstrates basic takeoff procedure using MAVROS
"""

import rclpy
from rclpy.node import Node
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode, CommandTOL
from std_msgs.msg import Header
import time


class TakeoffTest(Node):
    def __init__(self):
        super().__init__('takeoff_test')
        
        # State subscriber
        self.state_sub = self.create_subscription(
            State,
            '/mavros/state',
            self.state_callback,
            10
        )
        
        # Service clients
        self.arming_client = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.set_mode_client = self.create_client(SetMode, '/mavros/set_mode')
        self.takeoff_client = self.create_client(CommandTOL, '/mavros/cmd/takeoff')
        
        self.current_state = State()
        self.connected = False
        
        self.get_logger().info('🛫 Takeoff Test Node initialized')
        self.get_logger().info('⏳ Waiting for FCU connection...')
        
    def state_callback(self, msg):
        if not self.connected and msg.connected:
            self.get_logger().info('✅ Connected to FCU!')
        self.current_state = msg
        self.connected = msg.connected
    
    def wait_for_connection(self, timeout=30.0):
        """Wait for FCU connection"""
        start_time = time.time()
        rate = self.create_rate(2)
        
        while not self.connected and (time.time() - start_time) < timeout:
            self.get_logger().info(f'⏳ Waiting for connection... ({int(time.time() - start_time)}s)')
            rclpy.spin_once(self, timeout_sec=0.5)
            rate.sleep()
        
        return self.connected
    
    def set_mode(self, mode):
        """Set flight mode"""
        self.get_logger().info(f'🔄 Setting mode to: {mode}')
        
        while not self.set_mode_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn('⏳ Waiting for set_mode service...')
        
        req = SetMode.Request()
        req.custom_mode = mode
        
        future = self.set_mode_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        
        if future.result() is not None and future.result().mode_sent:
            self.get_logger().info(f'✅ Mode changed to: {mode}')
            return True
        else:
            self.get_logger().error(f'❌ Failed to change mode to: {mode}')
            return False
    
    def arm(self):
        """Arm the vehicle"""
        self.get_logger().info('🔒 Arming vehicle...')
        
        while not self.arming_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn('⏳ Waiting for arming service...')
        
        req = CommandBool.Request()
        req.value = True
        
        future = self.arming_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        
        if future.result() is not None and future.result().success:
            self.get_logger().info('✅ Vehicle armed!')
            return True
        else:
            self.get_logger().error('❌ Failed to arm vehicle')
            return False
    
    def takeoff(self, altitude=50.0):
        """Command takeoff"""
        self.get_logger().info(f'🛫 Commanding takeoff to {altitude}m...')
        
        while not self.takeoff_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn('⏳ Waiting for takeoff service...')
        
        req = CommandTOL.Request()
        req.min_pitch = 0.0
        req.yaw = 0.0
        req.latitude = 0.0
        req.longitude = 0.0
        req.altitude = altitude
        
        future = self.takeoff_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        
        if future.result() is not None and future.result().success:
            self.get_logger().info('✅ Takeoff command sent!')
            return True
        else:
            self.get_logger().error('❌ Takeoff command failed')
            return False
    
    def run_takeoff_sequence(self):
        """Execute complete takeoff sequence"""
        self.get_logger().info('=' * 60)
        self.get_logger().info('🚀 STARTING TAKEOFF SEQUENCE')
        self.get_logger().info('=' * 60)
        
        # Step 1: Wait for connection
        if not self.wait_for_connection(timeout=30.0):
            self.get_logger().error('❌ Failed to connect to FCU. Aborting.')
            return False
        
        time.sleep(2)
        
        # Step 2: Set to FBWA mode (Fly-By-Wire A - stabilized mode for fixed-wing)
        if not self.set_mode('FBWA'):
            self.get_logger().error('❌ Failed to set FBWA mode. Aborting.')
            return False
        
        time.sleep(2)
        
        # Step 3: Arm the vehicle
        if not self.arm():
            self.get_logger().error('❌ Failed to arm. Aborting.')
            return False
        
        time.sleep(2)
        
        # Step 4: Switch to AUTO mode for takeoff
        if not self.set_mode('AUTO'):
            self.get_logger().error('❌ Failed to set AUTO mode. Aborting.')
            return False
        
        time.sleep(2)
        
        # Step 5: Command takeoff
        if not self.takeoff(altitude=50.0):
            self.get_logger().error('❌ Takeoff command failed.')
            return False
        
        self.get_logger().info('=' * 60)
        self.get_logger().info('✅ TAKEOFF SEQUENCE COMPLETE!')
        self.get_logger().info('🛫 Vehicle should be climbing now...')
        self.get_logger().info('=' * 60)
        self.get_logger().info('')
        self.get_logger().info('💡 Monitor in MAVProxy console or watch Gazebo simulation')
        self.get_logger().info('💡 To switch to manual control: mode FBWA')
        self.get_logger().info('💡 To return and land: mode RTL')
        
        return True


def main(args=None):
    rclpy.init(args=args)
    
    node = TakeoffTest()
    
    try:
        success = node.run_takeoff_sequence()
        
        if success:
            # Keep node alive to monitor
            node.get_logger().info('')
            node.get_logger().info('📊 Node will continue running to monitor state...')
            node.get_logger().info('   Press Ctrl+C to exit')
            rclpy.spin(node)
        
    except KeyboardInterrupt:
        node.get_logger().info('⚠️  Interrupted by user')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
