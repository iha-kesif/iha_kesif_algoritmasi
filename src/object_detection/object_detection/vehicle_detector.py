#!/usr/bin/env python3
"""
YOLO-based Vehicle Detector Node

This node subscribes to camera images and detects vehicles using YOLOv8.
Supports both ROS2 image topics and GStreamer UDP streams.

Camera stream can be read via:
gst-launch-1.0 -v udpsrc port=5600 caps='application/x-rtp, media=(string)video, 
clock-rate=(int)90000, encoding-name=(string)H264' ! rtph264depay ! avdec_h264 ! 
videoconvert ! autovideosink sync=false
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
    from ultralytics import YOLO
    YOLO_AVAILABLE = True
except ImportError:
    YOLO_AVAILABLE = False
    print("WARNING: YOLOv8 (ultralytics) not installed. Install with: pip install ultralytics")


class VehicleDetectorNode(Node):
    """
    Vehicle detection node using YOLOv8
    
    Subscribes to:
        - /camera/image_raw (sensor_msgs/Image): Camera images
        - /uav/camera/image (sensor_msgs/Image): UAV camera images
    
    Publishes to:
        - /detections/vehicles (std_msgs/String): JSON-formatted vehicle detections
        - /detections/image (sensor_msgs/Image): Annotated image with detections
    
    Parameters:
        - confidence_threshold (float): Minimum confidence for detections (default: 0.5)
        - model_path (str): Path to YOLO model weights (default: 'yolov8n.pt')
        - use_gstreamer (bool): Use GStreamer pipeline for camera input (default: False)
        - gstreamer_port (int): UDP port for GStreamer stream (default: 5600)
    """
    
    def __init__(self):
        super().__init__('vehicle_detector')
        
        # Declare parameters
        self.declare_parameter('confidence_threshold', 0.5)
        self.declare_parameter('model_path', 'yolov8n.pt')
        self.declare_parameter('use_gstreamer', False)
        self.declare_parameter('gstreamer_port', 5600)
        
        # Get parameters
        self.confidence_threshold = self.get_parameter('confidence_threshold').value
        self.model_path = self.get_parameter('model_path').value
        self.use_gstreamer = self.get_parameter('use_gstreamer').value
        self.gstreamer_port = self.get_parameter('gstreamer_port').value
        
        # Initialize CV bridge
        self.bridge = CvBridge()
        
        # Initialize YOLO model
        self.model = None
        if YOLO_AVAILABLE:
            try:
                self.model = YOLO(self.model_path)
                self.get_logger().info(f'YOLO model loaded: {self.model_path}')
            except Exception as e:
                self.get_logger().error(f'Failed to load YOLO model: {e}')
        else:
            self.get_logger().warning('YOLO not available - running in stub mode')
        
        # Vehicle class IDs in COCO dataset
        # 2: car, 3: motorcycle, 5: bus, 7: truck
        self.vehicle_classes = [2, 3, 5, 7]
        
        # ROS subscriptions
        self.image_sub = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            10)
        
        self.uav_image_sub = self.create_subscription(
            Image,
            '/uav/camera/image',
            self.image_callback,
            10)
        
        # ROS publishers
        self.detection_pub = self.create_publisher(
            String,
            '/detections/vehicles',
            10)
        
        self.annotated_image_pub = self.create_publisher(
            Image,
            '/detections/image',
            10)
        
        # GStreamer video capture
        self.gst_cap = None
        if self.use_gstreamer:
            self.init_gstreamer()
            # Create timer for GStreamer frame processing
            self.create_timer(0.033, self.gstreamer_callback)  # ~30 FPS
        
        self.get_logger().info('Vehicle detector node initialized')
        self.get_logger().info(f'Confidence threshold: {self.confidence_threshold}')
        self.get_logger().info(f'GStreamer mode: {self.use_gstreamer}')
    
    def init_gstreamer(self):
        """Initialize GStreamer video capture"""
        try:
            # GStreamer pipeline for UDP H264 stream
            gst_pipeline = (
                f'udpsrc port={self.gstreamer_port} '
                'caps="application/x-rtp, media=(string)video, '
                'clock-rate=(int)90000, encoding-name=(string)H264" ! '
                'rtph264depay ! avdec_h264 ! videoconvert ! '
                'appsink sync=false'
            )
            self.gst_cap = cv2.VideoCapture(gst_pipeline, cv2.CAP_GSTREAMER)
            
            if self.gst_cap.isOpened():
                self.get_logger().info(f'GStreamer stream opened on port {self.gstreamer_port}')
            else:
                self.get_logger().error('Failed to open GStreamer stream')
                self.gst_cap = None
        except Exception as e:
            self.get_logger().error(f'GStreamer initialization error: {e}')
            self.gst_cap = None
    
    def gstreamer_callback(self):
        """Process frames from GStreamer stream"""
        if self.gst_cap is None or not self.gst_cap.isOpened():
            return
        
        ret, frame = self.gst_cap.read()
        if ret:
            self.process_frame(frame)
    
    def image_callback(self, msg):
        """Process ROS image message"""
        try:
            # Convert ROS Image to OpenCV format
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            self.process_frame(cv_image)
        except Exception as e:
            self.get_logger().error(f'Image conversion error: {e}')
    
    def process_frame(self, frame):
        """Process a single frame for vehicle detection"""
        if self.model is None:
            # Stub mode - just publish the frame
            self.publish_stub_detection(frame)
            return
        
        try:
            # Run YOLO inference
            results = self.model(frame, conf=self.confidence_threshold, verbose=False)
            
            # Process detections
            detections = []
            annotated_frame = frame.copy()
            
            for result in results:
                boxes = result.boxes
                for box in boxes:
                    # Get box coordinates
                    x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()
                    confidence = float(box.conf[0].cpu().numpy())
                    class_id = int(box.cls[0].cpu().numpy())
                    
                    # Filter for vehicles only
                    if class_id in self.vehicle_classes:
                        detection = {
                            'class_id': class_id,
                            'class_name': self.model.names[class_id],
                            'confidence': confidence,
                            'bbox': {
                                'x1': float(x1),
                                'y1': float(y1),
                                'x2': float(x2),
                                'y2': float(y2)
                            }
                        }
                        detections.append(detection)
                        
                        # Draw bounding box
                        cv2.rectangle(annotated_frame, 
                                    (int(x1), int(y1)), 
                                    (int(x2), int(y2)), 
                                    (0, 255, 0), 2)
                        
                        # Draw label
                        label = f"{self.model.names[class_id]}: {confidence:.2f}"
                        cv2.putText(annotated_frame, label, 
                                  (int(x1), int(y1) - 10),
                                  cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
            
            # Publish detections
            if detections:
                self.publish_detections(detections)
            
            # Publish annotated image
            self.publish_annotated_image(annotated_frame)
            
            if detections:
                self.get_logger().info(f'Detected {len(detections)} vehicles')
            
        except Exception as e:
            self.get_logger().error(f'Detection processing error: {e}')
    
    def publish_detections(self, detections):
        """Publish vehicle detections as JSON"""
        msg = String()
        msg.data = json.dumps({
            'timestamp': self.get_clock().now().to_msg().sec,
            'detections': detections
        })
        self.detection_pub.publish(msg)
    
    def publish_annotated_image(self, frame):
        """Publish annotated image"""
        try:
            msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            self.annotated_image_pub.publish(msg)
        except Exception as e:
            self.get_logger().error(f'Failed to publish annotated image: {e}')
    
    def publish_stub_detection(self, frame):
        """Publish stub detection when YOLO is not available"""
        # Just publish the original frame
        try:
            msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            self.annotated_image_pub.publish(msg)
        except Exception as e:
            self.get_logger().error(f'Failed to publish image: {e}')
    
    def destroy_node(self):
        """Cleanup resources"""
        if self.gst_cap is not None:
            self.gst_cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = VehicleDetectorNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
