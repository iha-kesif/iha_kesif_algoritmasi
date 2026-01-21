#!/usr/bin/env python3
"""
Test Detection System

Simple script to test the object detection and map interface system.
Publishes dummy camera images and vehicle detections for testing.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
import cv2
import numpy as np
import json
from cv_bridge import CvBridge
import time


class DetectionTestNode(Node):
    def __init__(self):
        super().__init__('detection_test')
        
        # Create CV Bridge
        self.bridge = CvBridge()
        
        # Publishers
        self.image_pub = self.create_publisher(Image, '/camera/image_raw', 10)
        self.detection_pub = self.create_publisher(String, '/uav/detections', 10)
        
        # Create timer for publishing test data
        self.timer = self.create_timer(0.1, self.timer_callback)  # 10 Hz
        
        # Counter for test data
        self.count = 0
        
        self.get_logger().info('Detection test node started')
        self.get_logger().info('Publishing test images to /camera/image_raw')
        self.get_logger().info('Publishing test detections to /uav/detections')
    
    def timer_callback(self):
        """Publish test image and detection data"""
        # Create a test image (640x480)
        img = self.create_test_image()
        
        # Publish image
        try:
            msg = self.bridge.cv2_to_imgmsg(img, encoding='bgr8')
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'camera_link'
            self.image_pub.publish(msg)
        except Exception as e:
            self.get_logger().error(f'Failed to publish image: {e}')
        
        # Publish detection every 30 frames (~3 seconds)
        if self.count % 30 == 0:
            self.publish_test_detection()
        
        self.count += 1
    
    def create_test_image(self):
        """Create a test image with some patterns"""
        # Create base image
        img = np.zeros((480, 640, 3), dtype=np.uint8)
        
        # Add gradient background
        for i in range(480):
            img[i, :] = [i // 2, 100, 200 - i // 3]
        
        # Add some text
        font = cv2.FONT_HERSHEY_SIMPLEX
        cv2.putText(img, f'Test Frame {self.count}', (10, 30), 
                   font, 1, (255, 255, 255), 2)
        
        # Add a moving rectangle (simulating a vehicle)
        x = int((self.count % 500) * 1.1)
        y = 200
        cv2.rectangle(img, (x, y), (x + 80, y + 50), (0, 255, 0), -1)
        cv2.putText(img, 'Car', (x + 10, y + 30), font, 0.6, (0, 0, 0), 2)
        
        # Add license plate simulation
        cv2.rectangle(img, (x + 15, y + 35), (x + 65, y + 45), (255, 255, 255), -1)
        cv2.putText(img, '34ABC', (x + 18, y + 43), font, 0.3, (0, 0, 0), 1)
        
        return img
    
    def publish_test_detection(self):
        """Publish a test detection as if a vehicle was found"""
        # Simulate Ankara coordinates with small random offset
        base_lat = 39.9334
        base_lon = 32.8597
        
        lat = base_lat + np.random.uniform(-0.001, 0.001)
        lon = base_lon + np.random.uniform(-0.001, 0.001)
        
        detection = {
            'type': 'detection',
            'id': f'vehicle_{self.count // 30}',
            'lat': lat,
            'lon': lon,
            'confidence': 0.85 + np.random.uniform(0, 0.1),
            'class': 'car',
            'plate': f'34 ABC {100 + (self.count // 30) % 900}',
            'timestamp': time.time()
        }
        
        msg = String()
        msg.data = json.dumps(detection)
        self.detection_pub.publish(msg)
        
        self.get_logger().info(f'Published test detection: {detection["plate"]} at ({lat:.6f}, {lon:.6f})')


def main(args=None):
    rclpy.init(args=args)
    
    node = DetectionTestNode()
    
    print("\n" + "="*70)
    print("Detection Test Node Running")
    print("="*70)
    print("\nPublishing test data:")
    print("  - Images: /camera/image_raw (10 Hz)")
    print("  - Detections: /uav/detections (~0.3 Hz)")
    print("\nTo view:")
    print("  - Images: ros2 run rqt_image_view rqt_image_view")
    print("  - Detections: ros2 topic echo /uav/detections")
    print("  - Map: http://localhost:8080")
    print("\nPress Ctrl+C to stop")
    print("="*70 + "\n")
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
