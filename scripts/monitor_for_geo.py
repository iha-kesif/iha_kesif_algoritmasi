#!/usr/bin/env python3
"""
Monitor telemetry for geolocalization debugging.
Shows: position, altitude, roll, pitch, yaw from /mavros/local_position/pose
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped
import math
import time


def quaternion_to_euler(quat):
    """Convert quaternion to roll, pitch, yaw in degrees."""
    x, y, z, w = quat.x, quat.y, quat.z, quat.w

    sinr_cosp = 2 * (w * x + y * z)
    cosr_cosp = 1 - 2 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2, sinp) if abs(sinp) >= 1 else math.asin(sinp)

    siny_cosp = 2 * (w * z + x * y)
    cosy_cosp = 1 - 2 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    roll_deg = math.degrees(roll)
    pitch_deg = math.degrees(pitch)
    yaw_deg = math.degrees(yaw)
    if yaw_deg < 0:
        yaw_deg += 360

    return roll_deg, pitch_deg, yaw_deg


class GeoMonitor(Node):
    def __init__(self):
        super().__init__("geo_monitor", allow_undeclared_parameters=True)
        self.data = None
        self.count = 0
        
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        
        self.create_subscription(
            PoseStamped,
            "/mavros/local_position/pose",
            self._callback,
            qos
        )
        
        print("[INFO] Listening to /mavros/local_position/pose")
    
    def _callback(self, msg):
        self.data = msg
        self.count += 1
        
        x = msg.pose.position.x
        y = msg.pose.position.y
        z = msg.pose.position.z
        roll, pitch, yaw = quaternion_to_euler(msg.pose.orientation)
        
        print(f"\n[#{self.count}] {time.strftime('%H:%M:%S')}")
        print(f"  Position (NED): X={x:.2f}m Y={y:.2f}m Z={z:.2f}m (Alt={-z:.2f}m)")
        print(f"  Rotation: Roll={roll:.1f}° Pitch={pitch:.1f}° Yaw={yaw:.1f}° (Compass)")


def main():
    if not rclpy.ok():
        rclpy.init()
    
    monitor = GeoMonitor()
    
    try:
        print("\nWaiting for telemetry (Ctrl+C to exit)...\n")
        rclpy.spin(monitor)
    except KeyboardInterrupt:
        print("\n[INFO] Stopped")
    finally:
        try:
            monitor.destroy_node()
        except:
            pass
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except:
                pass


if __name__ == "__main__":
    main()
