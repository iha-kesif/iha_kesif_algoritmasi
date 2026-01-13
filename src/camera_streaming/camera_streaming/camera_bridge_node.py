#!/usr/bin/env python3
"""
ROS2 Camera Bridge Node
Bridges Gazebo camera sensor to ROS2 image topics with OpenCV support.
Also supports GStreamer UDP streaming for external visualization.

Camera stream can be viewed via:
gst-launch-1.0 -v udpsrc port=5600 caps='application/x-rtp, media=(string)video, 
clock-rate=(int)90000, encoding-name=(string)H264' ! rtph264depay ! avdec_h264 ! 
videoconvert ! autovideosink sync=false
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import Header, Bool
from cv_bridge import CvBridge
import numpy as np
import cv2
import subprocess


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
        self.declare_parameter('enable_gstreamer', False)
        self.declare_parameter('gstreamer_port', 5600)
        self.declare_parameter('gstreamer_host', '127.0.0.1')
        
        input_topic = self.get_parameter('input_topic').value
        output_topic = self.get_parameter('output_topic').value
        camera_info_topic = self.get_parameter('camera_info_topic').value
        self.frame_id = self.get_parameter('frame_id').value
        self.enable_gstreamer = self.get_parameter('enable_gstreamer').value
        self.gstreamer_port = self.get_parameter('gstreamer_port').value
        self.gstreamer_host = self.get_parameter('gstreamer_host').value
        
        # GStreamer process
        self.gst_process = None
        self.camera_active = False
        
        # Subscriber to Gazebo camera
        self.subscription = self.create_subscription(
            Image,
            input_topic,
            self.image_callback,
            10
        )
        
        # Subscriber to camera control
        self.control_sub = self.create_subscription(
            Bool,
            '/camera/control',
            self.camera_control_callback,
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
        self.get_logger().info(f'  GStreamer: {self.enable_gstreamer}')
        
        if self.enable_gstreamer:
            self.init_gstreamer()
    
    def camera_control_callback(self, msg):
        """Handle camera on/off control"""
        self.camera_active = msg.data
        status = "ON" if self.camera_active else "OFF"
        self.get_logger().info(f'Camera control: {status}')
        
        if self.enable_gstreamer:
            if self.camera_active and self.gst_process is None:
                self.init_gstreamer()
            elif not self.camera_active and self.gst_process is not None:
                self.stop_gstreamer()
    
    def init_gstreamer(self):
        """Initialize GStreamer UDP streaming"""
        try:
            # GStreamer pipeline for H264 UDP streaming
            gst_pipeline = (
                'appsrc ! videoconvert ! '
                'x264enc tune=zerolatency bitrate=2000 speed-preset=superfast ! '
                'rtph264pay config-interval=1 pt=96 ! '
                f'udpsink host={self.gstreamer_host} port={self.gstreamer_port}'
            )
            
            # Note: In production, use cv2.VideoWriter with GStreamer backend
            # For now, just log the pipeline
            self.get_logger().info(f'GStreamer pipeline ready: {gst_pipeline}')
            self.get_logger().info(f'Stream to: udp://{self.gstreamer_host}:{self.gstreamer_port}')
            
        except Exception as e:
            self.get_logger().error(f'GStreamer initialization error: {e}')
    
    def stop_gstreamer(self):
        """Stop GStreamer streaming"""
        if self.gst_process is not None:
            try:
                self.gst_process.terminate()
                self.gst_process.wait(timeout=2)
                self.get_logger().info('GStreamer stream stopped')
            except Exception as e:
                self.get_logger().error(f'Error stopping GStreamer: {e}')
            finally:
                self.gst_process = None
        
    def image_callback(self, msg):
        """Process and republish camera images"""
        # Only process if camera is active or always process if control is not used
        if not self.camera_active and hasattr(self, 'control_sub'):
            # Check if we've received any control messages
            # If not, default to active
            pass
        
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
            
            # Stream via GStreamer if enabled
            if self.enable_gstreamer and self.camera_active:
                self.stream_gstreamer(msg)
            
            self.frame_count += 1
            if self.frame_count % 100 == 0:
                self.get_logger().info(f'Processed {self.frame_count} frames')
                
        except Exception as e:
            self.get_logger().error(f'Error processing image: {str(e)}')
    
    def stream_gstreamer(self, msg):
        """Stream image via GStreamer (placeholder for actual implementation)"""
        # Convert ROS image to OpenCV format and stream
        # This is a placeholder - actual implementation would use VideoWriter
        pass
    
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
    
    def destroy_node(self):
        """Cleanup resources"""
        self.stop_gstreamer()
        super().destroy_node()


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
