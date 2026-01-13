import time
import json
import random
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class DetectorStub(Node):
    def __init__(self):
        super().__init__('detector_stub')
        self.pub = self.create_publisher(String, 'uav/detections', 10)
        self.timer = self.create_timer(5.0, self.timer_callback)

    def timer_callback(self):
        # Publish a fake detection with random nearby coordinates for demo/testing
        lat = 40.0 + random.random() * 0.01
        lon = 29.0 + random.random() * 0.01
        payload = {
            'id': f"DETECT_{int(time.time())}",
            'lat': lat,
            'lon': lon,
            'confidence': round(random.random(), 2)
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.pub.publish(msg)
        self.get_logger().info(f"Published detection: {payload}")


def main(args=None):
    rclpy.init()
    node = DetectorStub()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
