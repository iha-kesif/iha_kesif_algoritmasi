#!/usr/bin/env python3
"""
ROS2 Camera Bridge Node
Bridges Gazebo camera sensor to ROS2 image topics with OpenCV support
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import Header
from cv_bridge import CvBridge
import numpy as np

class CameraBridgeNode(Node):
    def __init__(self):
        super().__init__('camera_bridge')
        
        # Create CV Bridge
        self.bridge = CvBridge()
        
        # Parameters
        self.declare_parameter('input_topic', '/camera/image_raw')
        self.declare_parameter('output_topic', '/uav/camera/image')
        self.declare_parameter('camera_info_topic', '/uav/camera/camera_info')
        self.declare_parameter('frame_id', 'camera_link')
        
        input_topic = self.get_parameter('input_topic').value
        output_topic = self.get_parameter('output_topic').value
        camera_info_topic = self.get_parameter('camera_info_topic').value
        self.frame_id = self.get_parameter('frame_id').value
        
        # Subscriber to Gazebo camera
        self.subscription = self.create_subscription(
            Image,
            input_topic,
            self.image_callback,
            10
        )
        
        # Publishers
        self.image_pub = self.create_publisher(Image, output_topic, 10)
        self.camera_info_pub = self.create_publisher(CameraInfo, camera_info_topic, 10)
        
        # Statistics
        self.frame_count = 0
        self.get_logger().info(f'Camera bridge started')
        self.get_logger().info(f'  Input: {input_topic}')
        self.get_logger().info(f'  Output: {output_topic}')
        self.get_logger().info(f'  Camera Info: {camera_info_topic}')
        
    def image_callback(self, msg):
        """Process and republish camera images"""
        try:
            # Republish with updated header
            output_msg = Image()
            output_msg.header = msg.header
            output_msg.header.frame_id = self.frame_id
            output_msg.height = msg.height
            output_msg.width = msg.width
            output_msg.encoding = msg.encoding
            output_msg.is_bigendian = msg.is_bigendian
            output_msg.step = msg.step
            output_msg.data = msg.data
            
            self.image_pub.publish(output_msg)
            
            # Publish camera info
            camera_info = self.create_camera_info(msg.width, msg.height, msg.header)
            self.camera_info_pub.publish(camera_info)
            
            self.frame_count += 1
            if self.frame_count % 100 == 0:
                self.get_logger().info(f'Processed {self.frame_count} frames')
                
        except Exception as e:
            self.get_logger().error(f'Error processing image: {str(e)}')
    
    def create_camera_info(self, width, height, header):
        """Create camera info message with calibration data"""
        camera_info = CameraInfo()
        camera_info.header = header
        camera_info.header.frame_id = self.frame_id
        camera_info.width = width
        camera_info.height = height
        
        # Camera intrinsic parameters (simplified - should be calibrated)
        # Assuming 80 degree horizontal FOV
        fx = width / (2.0 * np.tan(1.3962634 / 2.0))  # focal length x
        fy = fx  # focal length y (assuming square pixels)
        cx = width / 2.0  # principal point x
        cy = height / 2.0  # principal point y
        
        camera_info.k = [fx, 0.0, cx,
                         0.0, fy, cy,
                         0.0, 0.0, 1.0]
        
        camera_info.d = [0.0, 0.0, 0.0, 0.0, 0.0]  # No distortion
        
        camera_info.r = [1.0, 0.0, 0.0,
                         0.0, 1.0, 0.0,
                         0.0, 0.0, 1.0]
        
        camera_info.p = [fx, 0.0, cx, 0.0,
                         0.0, fy, cy, 0.0,
                         0.0, 0.0, 1.0, 0.0]
        
        camera_info.distortion_model = 'plumb_bob'
        
        return camera_info


def main(args=None):
    rclpy.init(args=args)
    
    try:
        node = CameraBridgeNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
