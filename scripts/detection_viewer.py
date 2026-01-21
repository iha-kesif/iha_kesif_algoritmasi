#!/usr/bin/env python3
"""
Detection Image Viewer
Simple OpenCV-based viewer for detection images from video_stream_detector
Run this script separately in a terminal to view the detection results.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2


class DetectionViewer(Node):
    def __init__(self):
        super().__init__('detection_viewer')
        
        self.bridge = CvBridge()
        self.window_name = 'UAV Detection Viewer'
        
        # Create window
        cv2.namedWindow(self.window_name, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(self.window_name, 1280, 720)
        
        # QoS profile
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        # Subscribe to detection image
        self.sub = self.create_subscription(
            Image,
            '/uav_control/detection_image',
            self.image_callback,
            qos
        )
        
        # Timer for cv2.waitKey (needed for window refresh)
        self.create_timer(0.033, self.display_timer)
        
        self.latest_frame = None
        self.frame_count = 0
        
        self.get_logger().info('Detection Viewer started')
        self.get_logger().info('Subscribed to /uav_control/detection_image')
        self.get_logger().info('Press Q to quit, S to save snapshot')
    
    def image_callback(self, msg):
        try:
            self.latest_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            self.frame_count += 1
        except Exception as e:
            self.get_logger().error(f'Image conversion error: {e}')
    
    def display_timer(self):
        if self.latest_frame is not None:
            cv2.imshow(self.window_name, self.latest_frame)
        
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            self.get_logger().info('Quit requested')
            cv2.destroyAllWindows()
            rclpy.shutdown()
        elif key == ord('s') and self.latest_frame is not None:
            filename = f'detection_snapshot_{self.frame_count}.jpg'
            cv2.imwrite(filename, self.latest_frame)
            self.get_logger().info(f'Saved: {filename}')


def main():
    rclpy.init()
    node = DetectionViewer()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
