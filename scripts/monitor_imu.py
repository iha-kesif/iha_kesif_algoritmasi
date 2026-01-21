#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu, MagneticField, FluidPressure
from sensor_msgs.msg import NavSatFix
from geometry_msgs.msg import PoseStamped
import math


class IMUMonitor(Node):
    def __init__(self):
        super().__init__('imu_monitor')
        
        qos_profile = QoSProfile(
            depth=qos_profile_sensor_data.depth,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=qos_profile_sensor_data.durability,
            history=HistoryPolicy.KEEP_LAST
        )
        
        self.imu_sub = self.create_subscription(
            Imu,
            '/mavros/imu/data',
            self.imu_callback,
            qos_profile
        )
        
        self.mag_sub = self.create_subscription(
            MagneticField,
            '/mavros/imu/mag',
            self.mag_callback,
            qos_profile
        )
        
        self.gps_sub = self.create_subscription(
            NavSatFix,
            '/mavros/global_position/global',
            self.gps_callback,
            qos_profile
        )
        
        self.local_pos_sub = self.create_subscription(
            PoseStamped,
            '/mavros/local_position/pose',
            self.local_pos_callback,
            qos_profile
        )
        
        self.barometer_sub = self.create_subscription(
            FluidPressure,
            '/mavros/imu/static_pressure',
            self.barometer_callback,
            qos_profile
        )
        
        self.latest_accel = None
        self.latest_gyro = None
        self.latest_mag = None
        self.latest_gps = None
        self.latest_local_pos = None
        self.latest_pressure = None
        
        self.display_timer = self.create_timer(0.1, self.display_callback)
        self.counter = 0
        
        self.print_header()
    
    def imu_callback(self, msg):
        self.latest_accel = msg.linear_acceleration
        self.latest_gyro = msg.angular_velocity
        
    def mag_callback(self, msg):
        self.latest_mag = msg.magnetic_field
    
    def gps_callback(self, msg):
        self.latest_gps = msg
    
    def local_pos_callback(self, msg):
        self.latest_local_pos = msg
    
    def barometer_callback(self, msg):
        self.latest_pressure = msg
    
    def print_header(self):
        print("\n" + "="*100)
        print("ACCEL (m/s²) | GYRO (rad/s) | MAG (µT) | GPS LLA | ECEF (m) | PRESSURE (HPa)")
        print("="*100)
    
    def lla_to_ecef(self, lat, lon, alt):
        """Convert LLA (Latitude, Longitude, Altitude) to ECEF coordinates"""
        lat_rad = math.radians(lat)
        lon_rad = math.radians(lon)
        
        # WGS84 constants
        a = 6378137.0  # Earth semi-major axis
        e2 = 6.69437999014132e-3  # First eccentricity squared
        
        N = a / math.sqrt(1 - e2 * math.sin(lat_rad)**2)
        
        X = (N + alt) * math.cos(lat_rad) * math.cos(lon_rad)
        Y = (N + alt) * math.cos(lat_rad) * math.sin(lon_rad)
        Z = (N * (1 - e2) + alt) * math.sin(lat_rad)
        
        return X, Y, Z
    
    def display_callback(self):
        self.counter += 1
        
        if self.counter % 150 == 0:
            self.print_header()
        
        if self.latest_accel:
            accel_str = f"{self.latest_accel.x:9.6f} {self.latest_accel.y:9.6f} {self.latest_accel.z:9.6f}"
        else:
            accel_str = f"{'N/A':>9} {'N/A':>9} {'N/A':>9}"
        
        if self.latest_gyro:
            gyro_str = f"{self.latest_gyro.x:7.4f} {self.latest_gyro.y:7.4f} {self.latest_gyro.z:7.4f}"
        else:
            gyro_str = f"{'N/A':>9} {'N/A':>9} {'N/A':>9}"
        
        if self.latest_mag:
            mag_x = self.latest_mag.x * 1e6
            mag_y = self.latest_mag.y * 1e6
            mag_z = self.latest_mag.z * 1e6
            mag_str = f"{mag_x:9.2f} {mag_y:9.2f} {mag_z:9.2f}"
        else:
            mag_str = f"{'N/A':>9} {'N/A':>9} {'N/A':>9}"
        
        # GPS LLA
        if self.latest_gps:
            lat = self.latest_gps.latitude
            lon = self.latest_gps.longitude
            alt = self.latest_gps.altitude
            gps_str = f"{lat:9.8f} {lon:9.8f} {alt:5.2f}"
            
            # Calculate ECEF from LLA
            ecef_x, ecef_y, ecef_z = self.lla_to_ecef(lat, lon, alt)
            ecef_str = f"{ecef_x:9.2f} {ecef_y:9.2f} {ecef_z:9.2f}"
        else:
            gps_str = f"{'N/A':>9} {'N/A':>9} {'N/A':>9}"
            ecef_str = f"{'N/A':>9} {'N/A':>9} {'N/A':>9}"
        
        # Barometer (pressure in HPA)
        if self.latest_pressure:
            # atm to hpa
            pressure_hpa = self.latest_pressure.fluid_pressure / 100.0
            pressure_str = f"{pressure_hpa:7.2f}"

        else:
            pressure_str = f"{'N/A':>7}"
        
        print(f"{accel_str} | {gyro_str} | {mag_str} | {gps_str} | {ecef_str} | {pressure_str}")


def main(args=None):
    rclpy.init(args=args)
    node = IMUMonitor()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n✅ Monitor stopped")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()


if __name__ == '__main__':
    main()
