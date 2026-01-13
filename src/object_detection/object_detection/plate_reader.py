#!/usr/bin/env python3
"""
License Plate Reader Node

This node receives vehicle detections and attempts to read license plates.
Can use OCR or simple text detection methods.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
import cv2
import json
import numpy as np

try:
    import easyocr
    EASYOCR_AVAILABLE = True
except ImportError:
    EASYOCR_AVAILABLE = False
    print("WARNING: EasyOCR not installed. Install with: pip install easyocr")


class PlateReaderNode(Node):
    """
    License plate reader using OCR
    
    Subscribes to:
        - /detections/vehicles (std_msgs/String): Vehicle detections
        - /detections/image (sensor_msgs/Image): Annotated images with detections
    
    Publishes to:
        - /detections/plates (std_msgs/String): JSON-formatted plate readings
    
    Parameters:
        - languages (list): OCR languages to use (default: ['en', 'tr'])
        - confidence_threshold (float): Minimum confidence for plate reading (default: 0.6)
    """
    
    def __init__(self):
        super().__init__('plate_reader')
        
        # Declare parameters
        self.declare_parameter('languages', ['en', 'tr'])
        self.declare_parameter('confidence_threshold', 0.6)
        
        # Get parameters
        self.languages = self.get_parameter('languages').value
        self.confidence_threshold = self.get_parameter('confidence_threshold').value
        
        # Initialize CV bridge
        self.bridge = CvBridge()
        
        # Initialize OCR reader
        self.reader = None
        if EASYOCR_AVAILABLE:
            try:
                self.reader = easyocr.Reader(self.languages, gpu=False)
                self.get_logger().info(f'EasyOCR initialized with languages: {self.languages}')
            except Exception as e:
                self.get_logger().error(f'Failed to initialize EasyOCR: {e}')
        else:
            self.get_logger().warning('EasyOCR not available - running in stub mode')
        
        # Store current image
        self.current_image = None
        
        # ROS subscriptions
        self.detection_sub = self.create_subscription(
            String,
            '/detections/vehicles',
            self.detection_callback,
            10)
        
        self.image_sub = self.create_subscription(
            Image,
            '/detections/image',
            self.image_callback,
            10)
        
        # ROS publishers
        self.plate_pub = self.create_publisher(
            String,
            '/detections/plates',
            10)
        
        self.get_logger().info('Plate reader node initialized')
    
    def image_callback(self, msg):
        """Store the latest image"""
        try:
            self.current_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'Image conversion error: {e}')
    
    def detection_callback(self, msg):
        """Process vehicle detections and attempt to read plates"""
        if self.current_image is None:
            return
        
        try:
            data = json.loads(msg.data)
            detections = data.get('detections', [])
            
            plates_detected = []
            
            for detection in detections:
                bbox = detection.get('bbox', {})
                if not bbox:
                    continue
                
                # Extract vehicle region
                x1 = int(bbox['x1'])
                y1 = int(bbox['y1'])
                x2 = int(bbox['x2'])
                y2 = int(bbox['y2'])
                
                # Ensure coordinates are within image bounds
                h, w = self.current_image.shape[:2]
                x1 = max(0, x1)
                y1 = max(0, y1)
                x2 = min(w, x2)
                y2 = min(h, y2)
                
                vehicle_roi = self.current_image[y1:y2, x1:x2]
                
                # Read plate from vehicle ROI
                plate_text = self.read_plate(vehicle_roi)
                
                if plate_text:
                    plate_info = {
                        'vehicle_class': detection.get('class_name'),
                        'vehicle_confidence': detection.get('confidence'),
                        'plate_text': plate_text,
                        'bbox': bbox
                    }
                    plates_detected.append(plate_info)
            
            # Publish plate detections
            if plates_detected:
                self.publish_plates(plates_detected)
                self.get_logger().info(f'Read {len(plates_detected)} plates')
            
        except Exception as e:
            self.get_logger().error(f'Detection processing error: {e}')
    
    def read_plate(self, roi):
        """
        Attempt to read license plate from ROI
        
        Returns:
            str: Detected plate text or None
        """
        if self.reader is None:
            # Stub mode - return dummy plate
            return self.stub_plate_detection(roi)
        
        try:
            # Use OCR to read text
            results = self.reader.readtext(roi)
            
            # Filter and process results
            for (bbox, text, confidence) in results:
                # Turkish plate format: XX YYY ZZ or XX YYYYY
                # Clean and validate text
                text = text.upper().strip()
                text = ''.join(c for c in text if c.isalnum() or c.isspace())
                
                if confidence > self.confidence_threshold and len(text) >= 5:
                    # Basic validation for Turkish plate format
                    if self.is_valid_plate_format(text):
                        return text
            
            return None
            
        except Exception as e:
            self.get_logger().error(f'Plate reading error: {e}')
            return None
    
    def is_valid_plate_format(self, text):
        """
        Validate if text matches Turkish license plate format
        
        Turkish format: 2 digits + 3-5 alphanumeric characters
        Example: 34 ABC 12, 34 ABC 123, 06 XYZ 45
        """
        # Remove spaces for validation
        text_no_space = text.replace(' ', '')
        
        # Should have 6-9 characters
        if len(text_no_space) < 6 or len(text_no_space) > 9:
            return False
        
        # First two characters should be digits (city code)
        if not text_no_space[:2].isdigit():
            return False
        
        # Rest should be alphanumeric
        if not text_no_space[2:].isalnum():
            return False
        
        return True
    
    def stub_plate_detection(self, roi):
        """
        Stub plate detection when OCR is not available
        Returns None or dummy data based on ROI characteristics
        """
        # Simple heuristic: look for white/light colored regions that might be plates
        if roi is None or roi.size == 0:
            return None
        
        # Convert to grayscale
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        
        # Look for bright regions (plates are usually white)
        bright_pixels = np.sum(gray > 200)
        total_pixels = gray.size
        
        # If more than 10% of pixels are bright, assume there might be a plate
        if bright_pixels / total_pixels > 0.1:
            # Return a dummy plate for testing
            return "34 ABC 123"
        
        return None
    
    def publish_plates(self, plates):
        """Publish detected plates as JSON"""
        msg = String()
        msg.data = json.dumps({
            'timestamp': self.get_clock().now().to_msg().sec,
            'plates': plates
        })
        self.plate_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = PlateReaderNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
