#!/usr/bin/env python3
"""
Quick script to set ArduPilot home position and check local_position data flow
"""

import rclpy
from rclpy.node import Node
from mavros_msgs.srv import CommandLong
from geographic_msgs.msg import GeoPointStamped
from geometry_msgs.msg import PoseStamped
import time


class HomeAndLocalCheck(Node):
    def __init__(self):
        super().__init__('home_and_local_check')
        
        # Service client to send MAVLink commands
        self.cmd_client = self.create_client(CommandLong, '/mavros/cmd/command')
        
        # Subscriber to check if local_position starts publishing
        self.pose_sub = self.create_subscription(
            PoseStamped,
            '/mavros/local_position/pose',
            self.pose_callback,
            10
        )
        
        self.pose_received = False
        self.get_logger().info('Waiting for services...')
        
        # Wait for service
        while not self.cmd_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().warn('Command service not available, waiting...')
        
        self.get_logger().info('Services ready, setting home position...')
        self.set_home()
        
    def pose_callback(self, msg):
        if not self.pose_received:
            self.pose_received = True
            self.get_logger().info(f'✅ Local position data received!')
            self.get_logger().info(f'Position: x={msg.pose.position.x:.2f}, y={msg.pose.position.y:.2f}, z={msg.pose.position.z:.2f}')
    
    def set_home(self):
        """Send SET_HOME_POSITION command (MAV_CMD_DO_SET_HOME)"""
        req = CommandLong.Request()
        req.command = 179  # MAV_CMD_DO_SET_HOME
        req.param1 = 0.0   # Use current location
        req.param5 = 0.0   # latitude (ignored when param1=0)
        req.param6 = 0.0   # longitude (ignored when param1=0)
        req.param7 = 0.0   # altitude (ignored when param1=0)
        
        future = self.cmd_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        
        if future.result() is not None:
            result = future.result()
            if result.success:
                self.get_logger().info('✅ Home position set successfully')
            else:
                self.get_logger().warn(f'⚠️  Set home returned: success={result.success}, result={result.result}')
        else:
            self.get_logger().error('❌ Set home service call failed')
        
        # Wait a bit for EKF to process
        self.get_logger().info('Waiting 5 seconds for EKF to initialize...')
        time.sleep(5)
        
        if not self.pose_received:
            self.get_logger().warn('❌ Still no local_position data after setting home')
            self.get_logger().warn('Check ArduPilot xterm window for EKF/GPS messages')
            self.get_logger().warn('Check Gazebo terminal for JSON connection messages')
        else:
            self.get_logger().info('✅ Local position is publishing!')


def main():
    rclpy.init()
    node = HomeAndLocalCheck()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
