"""
UAV Control Library - Shared utilities and functions
"""

from .geo_utils import (
    # Constants
    EARTH_RADIUS_M,
    DEG_TO_RAD,
    RAD_TO_DEG,
    WGS84_E2,
    
    # Coordinate transformations
    quaternion_to_euler,
    ned_to_gnss,
    gnss_to_ned,
    gnss_distance,
    
    # FOV calculations
    fov_footprint_ned,
    fov_footprint_lla,
    calculate_fov_footprint_ned,
    calculate_fov_footprint_lla,
    polygon_area_m2,
)

__all__ = [
    'EARTH_RADIUS_M',
    'DEG_TO_RAD',
    'RAD_TO_DEG',
    'WGS84_E2',
    'quaternion_to_euler',
    'ned_to_gnss',
    'gnss_to_ned',
    'gnss_distance',
    'fov_footprint_ned',
    'fov_footprint_lla',
    'calculate_fov_footprint_ned',
    'calculate_fov_footprint_lla',
    'polygon_area_m2',
]
