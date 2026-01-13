#!/usr/bin/env python3
"""
OpenCV Camera Viewer for UAV Simulation
Views the camera feed from the UAV in Gazebo simulation using OpenCV
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np

class CameraViewerNode(Node):
    def __init__(self):
        super().__init__('camera_viewer')
        
        # Create CV Bridge
        self.bridge = CvBridge()
        
        # Subscribe to camera topic
        self.camera_topic = self.declare_parameter('camera_topic', '/camera/image_raw').value
        self.subscription = self.create_subscription(
            Image,
            self.camera_topic,
            self.image_callback,
            10
        )
        
        # Window settings
        self.window_name = 'UAV Camera Feed'
        cv2.namedWindow(self.window_name, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(self.window_name, 1280, 720)
        
        # Status
        self.frame_count = 0
        self.get_logger().info(f'Camera viewer started. Listening on: {self.camera_topic}')
        self.get_logger().info('Press "q" to quit, "s" to save snapshot')
        
    def image_callback(self, msg):
        try:
            # Convert ROS Image to OpenCV format
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            
            # Add overlay information
            self.frame_count += 1
            overlay = cv_image.copy()
            
            # Add frame counter
            cv2.putText(overlay, f'Frame: {self.frame_count}', 
                       (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 
                       0.7, (0, 255, 0), 2)
            
            # Add timestamp
            timestamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            cv2.putText(overlay, f'Time: {timestamp:.2f}s', 
                       (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 
                       0.7, (0, 255, 0), 2)
            
            # Add image size
            h, w = cv_image.shape[:2]
            cv2.putText(overlay, f'Size: {w}x{h}', 
                       (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 
                       0.7, (0, 255, 0), 2)
            
            # Display the image
            cv2.imshow(self.window_name, overlay)
            
            # Handle keyboard input
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                self.get_logger().info('Quit requested by user')
                rclpy.shutdown()
            elif key == ord('s'):
                filename = f'snapshot_{self.frame_count}.jpg'
                cv2.imwrite(filename, cv_image)
                self.get_logger().info(f'Snapshot saved: {filename}')
                
        except Exception as e:
            self.get_logger().error(f'Error processing image: {str(e)}')
    
    def __del__(self):
        cv2.destroyAllWindows()


def main(args=None):
    rclpy.init(args=args)
    
    try:
        node = CameraViewerNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
