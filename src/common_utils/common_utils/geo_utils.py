#!/usr/bin/env python3
"""
Geo Utils - Geographic coordinate transformations and FOV calculations

Provides:
- NED <-> GNSS conversions
- Distance and bearing calculations
- Camera FOV footprint calculations (NED and LLA)
- Quaternion to Euler conversions
"""

import math
from typing import Tuple, List

# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------

EARTH_RADIUS_M = 6371000.0
DEG_TO_RAD = math.pi / 180.0
RAD_TO_DEG = 180.0 / math.pi
WGS84_E2 = 0.00669437999014132  # WGS84 eccentricity^2


# ---------------------------------------------------------------------------
# Coordinate Transformations
# ---------------------------------------------------------------------------

def quaternion_to_euler(quat) -> Tuple[float, float, float]:
    """
    Convert quaternion to Euler angles (roll, pitch, yaw) in degrees.
    
    Args:
        quat: Quaternion object with x, y, z, w attributes
        
    Returns:
        Tuple of (roll_deg, pitch_deg, yaw_deg)
    """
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


def ned_to_gnss(home_lat: float, home_lon: float, home_alt: float, 
                ned_x: float, ned_y: float, ned_z: float) -> Tuple[float, float, float]:
    """
    Convert NED (North-East-Down) coordinates to GNSS (lat/lon/alt).
    
    Args:
        home_lat: Home latitude (degrees)
        home_lon: Home longitude (degrees)
        home_alt: Home altitude (meters)
        ned_x: North offset (meters)
        ned_y: East offset (meters)
        ned_z: Down offset (meters, positive down)
        
    Returns:
        Tuple of (target_lat, target_lon, target_alt)
    """
    lat_rad = home_lat * DEG_TO_RAD

    M = EARTH_RADIUS_M * (1 - WGS84_E2) / (1 - WGS84_E2 * math.sin(lat_rad) ** 2) ** 1.5
    N = EARTH_RADIUS_M / math.sqrt(1 - WGS84_E2 * math.sin(lat_rad) ** 2)

    dlat = ned_x / M
    dlon = ned_y / (N * math.cos(lat_rad))
    dalt = -ned_z

    target_lat = home_lat + dlat * RAD_TO_DEG
    target_lon = home_lon + dlon * RAD_TO_DEG
    target_alt = home_alt + dalt
    return target_lat, target_lon, target_alt


def gnss_to_ned(home_lat: float, home_lon: float, home_alt: float,
                target_lat: float, target_lon: float, target_alt: float) -> Tuple[float, float, float]:
    """
    Convert GNSS coordinates to NED offsets from home.
    
    Args:
        home_lat: Home latitude (degrees)
        home_lon: Home longitude (degrees)
        home_alt: Home altitude (meters)
        target_lat: Target latitude (degrees)
        target_lon: Target longitude (degrees)
        target_alt: Target altitude (meters)
        
    Returns:
        Tuple of (ned_x, ned_y, ned_z) in meters
    """
    home_lat_rad = home_lat * DEG_TO_RAD
    target_lat_rad = target_lat * DEG_TO_RAD
    
    dlat = target_lat - home_lat
    dlon = target_lon - home_lon
    
    M = EARTH_RADIUS_M * (1 - WGS84_E2) / (1 - WGS84_E2 * math.sin(home_lat_rad) ** 2) ** 1.5
    N = EARTH_RADIUS_M / math.sqrt(1 - WGS84_E2 * math.sin(home_lat_rad) ** 2)
    
    ned_x = dlat * DEG_TO_RAD * M
    ned_y = dlon * DEG_TO_RAD * N * math.cos(home_lat_rad)
    ned_z = -(target_alt - home_alt)
    
    return ned_x, ned_y, ned_z


def gnss_distance(lat1: float, lon1: float, lat2: float, lon2: float) -> Tuple[float, float]:
    """
    Calculate distance and bearing between two GNSS points.
    
    Args:
        lat1: First point latitude (degrees)
        lon1: First point longitude (degrees)
        lat2: Second point latitude (degrees)
        lon2: Second point longitude (degrees)
        
    Returns:
        Tuple of (distance_m, bearing_deg)
    """
    lat1_rad = lat1 * DEG_TO_RAD
    lat2_rad = lat2 * DEG_TO_RAD
    dlon = (lon2 - lon1) * DEG_TO_RAD

    a = (math.sin((lat2_rad - lat1_rad) / 2) ** 2 +
         math.cos(lat1_rad) * math.cos(lat2_rad) * math.sin(dlon / 2) ** 2)
    c = 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))
    distance_m = EARTH_RADIUS_M * c

    y = math.sin(dlon) * math.cos(lat2_rad)
    x = (math.cos(lat1_rad) * math.sin(lat2_rad) -
         math.sin(lat1_rad) * math.cos(lat2_rad) * math.cos(dlon))
    bearing_rad = math.atan2(y, x)
    bearing_deg = bearing_rad * RAD_TO_DEG
    if bearing_deg < 0:
        bearing_deg += 360
    return distance_m, bearing_deg


def calculate_fov_footprint_ned(fov_h_deg: float, fov_v_deg: float, altitude: float,
                                cam_pitch_deg: float = 0.0, cam_yaw_deg: float = 0.0) -> Tuple[float, List[Tuple[float, float]]]:
    """
    Calculate camera FOV footprint on ground in NED coordinates.
    
    Args:
        fov_h_deg: Horizontal field of view (degrees)
        fov_v_deg: Vertical field of view (degrees)
        altitude: Camera altitude above ground (meters)
        cam_pitch_deg: Camera pitch angle (degrees, positive = looking up, 0 = forward, -90 = down)
        cam_yaw_deg: Camera yaw offset (degrees, optional, adds to platform heading)
        
    Returns:
        Tuple of (area_m2, corners_ned) where corners_ned is a list of (north, east) tuples
        representing the 4 corners of the FOV footprint
    """
    # Convert angles to radians
    h_angle_rad = fov_h_deg * DEG_TO_RAD / 2.0
    v_angle_rad = fov_v_deg * DEG_TO_RAD / 2.0
    cam_pitch_rad = cam_pitch_deg * DEG_TO_RAD
    cam_yaw_rad = cam_yaw_deg * DEG_TO_RAD

    
    # Calculate corner angles in camera frame
    # Top-left, top-right, bottom-right, bottom-left
    corner_angles = [
        (-h_angle_rad, v_angle_rad),   # TL
        (h_angle_rad, v_angle_rad),    # TR
        (h_angle_rad, -v_angle_rad),   # BR
        (-h_angle_rad, -v_angle_rad),  # BL
    ]
    
    corners_ned = []
    
    for h_angle, v_angle in corner_angles:
        # Apply camera pitch (tilt up/down) by shifting vertical angle
        v_total = v_angle + cam_pitch_rad
        h_total = h_angle + cam_yaw_rad

        # Guard against extreme angles to avoid exploding tan near 90°
        limit = math.radians(89.5)
        v_clamped = max(-limit, min(limit, v_total))
        h_clamped = max(-limit, min(limit, h_total))

        east_cam = altitude * math.tan(h_clamped)
        north_cam = altitude * math.tan(v_clamped)

        corners_ned.append((north_cam, east_cam))
    
    # Calculate area using shoelace formula
    area_m2 = 0.0
    n = len(corners_ned)
    for i in range(n):
        j = (i + 1) % n
        area_m2 += corners_ned[i][0] * corners_ned[j][1]
        area_m2 -= corners_ned[j][0] * corners_ned[i][1]
    area_m2 = abs(area_m2) / 2.0
    
    return area_m2, corners_ned


def calculate_fov_footprint_lla(home_lat: float, home_lon: float, home_alt: float,
                                fov_h_deg: float, fov_v_deg: float, altitude: float,
                                cam_pitch_deg: float = 0.0, cam_yaw_deg: float = 0.0,
                                heading_deg: float = 0.0) -> Tuple[float, List[Tuple[float, float]]]:
    """
    Calculate camera FOV footprint on ground in LLA (Lat/Lon/Alt) coordinates.
    
    Args:
        home_lat: Camera latitude position (degrees)
        home_lon: Camera longitude position (degrees)
        home_alt: Camera altitude position (meters MSL)
        fov_h_deg: Horizontal field of view (degrees)
        fov_v_deg: Vertical field of view (degrees)
        altitude: Camera altitude above ground (meters AGL)
        cam_pitch_deg: Camera pitch angle (degrees, positive = looking up)
        cam_yaw_deg: Camera yaw offset (degrees, optional)
        heading_deg: Platform heading (degrees, 0=North, 90=East)
        
    Returns:
        Tuple of (area_m2, corners_lla) where corners_lla is a list of (lat, lon) tuples
        representing the 4 corners of the FOV footprint
    """
    # Get NED footprint first
    area_m2, corners_ned = calculate_fov_footprint_ned(
        fov_h_deg, fov_v_deg, altitude, cam_pitch_deg, cam_yaw_deg
    )
    
    # Rotate NED corners by heading
    heading_rad = heading_deg * DEG_TO_RAD
    cos_h = math.cos(heading_rad)
    sin_h = math.sin(heading_rad)
    
    corners_lla = []
    for north, east in corners_ned:
        # Rotate to world frame
        north_world = north * cos_h - east * sin_h
        east_world = north * sin_h + east * cos_h
        
        # Convert to LLA
        lat, lon, _ = ned_to_gnss(home_lat, home_lon, home_alt, 
                                   north_world, east_world, 0.0)
        corners_lla.append((lat, lon))
    
    return area_m2, corners_lla


# ---------------------------------------------------------------------------
# Helper Functions
# ---------------------------------------------------------------------------

def polygon_area_m2(corners_lla: List[Tuple[float, float]]) -> float:
    """
    Calculate area of polygon defined by LLA corners (using planar approximation).
    
    Args:
        corners_lla: List of (lat, lon) tuples
        
    Returns:
        Area in square meters
    """
    if len(corners_lla) < 3:
        return 0.0
    
    # Use first point as reference
    ref_lat, ref_lon = corners_lla[0]
    
    # Convert to local XY
    corners_xy = []
    for lat, lon in corners_lla:
        ned_x, ned_y, _ = gnss_to_ned(ref_lat, ref_lon, 0, lat, lon, 0)
        corners_xy.append((ned_x, ned_y))
    
    # Shoelace formula
    area = 0.0
    n = len(corners_xy)
    for i in range(n):
        j = (i + 1) % n
        area += corners_xy[i][0] * corners_xy[j][1]
        area -= corners_xy[j][0] * corners_xy[i][1]
    
    return abs(area) / 2.0


if __name__ == "__main__":
    # Test FOV calculations
    print("Testing FOV calculations...")
    
    # Example: 1920x1080 camera at 100m altitude, 90° HFOV, 60° VFOV
    area_ned, corners_ned = calculate_fov_footprint_ned(
        fov_h_deg=90.0,
        fov_v_deg=60.0,
        altitude=100.0,
        cam_pitch_deg=0.0
    )
    
    print(f"\nNED Footprint:")
    print(f"  Area: {area_ned:.2f} m²")
    print(f"  Corners (N, E):")
    for i, (n, e) in enumerate(corners_ned):
        print(f"    {i+1}: ({n:>8.2f}, {e:>8.2f})")
    
    # Example with LLA
    home_lat, home_lon = 28.88965711566519, 41.027899746055354
    area_lla, corners_lla = calculate_fov_footprint_lla(
        home_lat=home_lat,
        home_lon=home_lon,
        home_alt=100.0,
        fov_h_deg=90.0,
        fov_v_deg=60.0,
        altitude=100.0,
        cam_pitch_deg=0.0,
        heading_deg=45.0  # NE direction
    )
    
    print(f"\nLLA Footprint (heading 45°):")
    print(f"  Area: {area_lla:.2f} m²")
    print(f"  Corners (Lat, Lon):")
    for i, (lat, lon) in enumerate(corners_lla):
        print(f"    {i+1}: ({lat:.8f}, {lon:.8f})")


from typing import List, Tuple, Optional
import math

# (geo_utils içindeki DEG_TO_RAD, RAD_TO_DEG, gnss_to_ned, ned_to_gnss'ı kullanıyor)

def generate_lawnmower_scan_waypoints_lla(
    polygon_lla: List[Tuple[float, float]],
    home_lat: float,
    home_lon: float,
    home_alt_msl: float,
    altitude_agl_m: float,
    fov_h_deg: float,
    fov_v_deg: float,
    overlap: float = 0.25,
    sweep_heading_deg: float = 0.0,
    margin_m: float = 0.0,
    start_near_home: bool = True,
) -> List[Tuple[float, float, float]]:
    """
    Generate lawnmower (back-and-forth) scan waypoints that cover the polygon.

    Args:
        polygon_lla: [(lat, lon), ...] polygon vertices (closed or open). Must be simple.
        home_lat/home_lon/home_alt_msl: reference for NED conversions
        altitude_agl_m: scan altitude above ground (AGL)
        fov_h_deg/fov_v_deg: camera FOV used to determine swath width
        overlap: 0..0.9, fraction of overlap between adjacent swaths
        sweep_heading_deg: direction of sweep lines in world frame (0=N, 90=E)
        margin_m: optional outward margin (meters). (simple approx: shifts sweep range only)
        start_near_home: if True, choose first segment end closer to home for shorter transit

    Returns:
        waypoints_lla: [(lat, lon, alt_msl), ...] ordered boustrophedon route
    """

    # ------------------------
    # Helpers (local)
    # ------------------------
    def _ensure_closed(poly: List[Tuple[float, float]]) -> List[Tuple[float, float]]:
        if len(poly) < 3:
            raise ValueError("polygon_lla must have at least 3 points")
        if poly[0] != poly[-1]:
            return poly + [poly[0]]
        return poly

    def _rotate_xy(x: float, y: float, ang_rad: float) -> Tuple[float, float]:
        c = math.cos(ang_rad)
        s = math.sin(ang_rad)
        return (x * c - y * s, x * s + y * c)

    def _line_intersections_with_horizontal(poly_xy: List[Tuple[float, float]], y0: float) -> List[float]:
        """
        Intersect polygon (closed) with horizontal line y=y0 in 2D.
        Returns sorted list of x intersection coordinates.
        Robust-ish even/odd rule handling:
          - Ignores horizontal edges
          - Uses half-open interval on upper endpoint to avoid double counting vertices
        """
        xs = []
        for i in range(len(poly_xy) - 1):
            x1, y1 = poly_xy[i]
            x2, y2 = poly_xy[i + 1]

            # Skip horizontal edges
            if abs(y2 - y1) < 1e-12:
                continue

            # Ensure y1 < y2
            if y1 > y2:
                x1, y1, x2, y2 = x2, y2, x1, y1

            # Half-open: include y1, exclude y2
            if y0 < y1 or y0 >= y2:
                continue

            t = (y0 - y1) / (y2 - y1)
            x_int = x1 + t * (x2 - x1)
            xs.append(x_int)

        xs.sort()
        return xs

    # ------------------------
    # 0) Normalize polygon
    # ------------------------
    poly_lla = _ensure_closed(polygon_lla)

    # ------------------------
    # 1) Convert polygon to local NED (x=N, y=E) plane as XY
    # ------------------------
    poly_xy = []
    for lat, lon in poly_lla:
        n, e, _ = gnss_to_ned(home_lat, home_lon, home_alt_msl, lat, lon, home_alt_msl)
        poly_xy.append((n, e))  # x=north, y=east

    # ------------------------
    # 2) Rotate polygon so sweep direction becomes +X
    #    sweep_heading_deg: 0=N means sweep along North => already x-axis.
    # ------------------------
    sweep_rad = sweep_heading_deg * DEG_TO_RAD
    # Rotate by -sweep to align sweep direction to x-axis
    poly_rot = [_rotate_xy(x, y, -sweep_rad) for (x, y) in poly_xy]

    # ------------------------
    # 3) Determine swath spacing from camera footprint (nadir approximation)
    #    Swath width perpendicular to sweep ~ ground width of HFOV if sweep axis is along footprint "width".
    #    Here we assume camera is nadir and footprint is symmetric: width = 2*h*tan(HFOV/2)
    # ------------------------
    half_h = (fov_h_deg * DEG_TO_RAD) / 2.0
    half_v = (fov_v_deg * DEG_TO_RAD) / 2.0
    footprint_w = 2.0 * altitude_agl_m * math.tan(half_h)
    footprint_h = 2.0 * altitude_agl_m * math.tan(half_v)

    # We sweep along X, step along Y. Use footprint_h or footprint_w?
    # If camera image width corresponds to "cross-track" depends on yaw; for nadir mapping, either is fine if consistent.
    # Common choice: cross-track step uses the smaller dimension to guarantee coverage if unsure.
    swath = min(footprint_w, footprint_h)

    overlap = max(0.0, min(0.9, overlap))
    step_y = swath * (1.0 - overlap)
    if step_y < 1e-3:
        raise ValueError("overlap too high -> step becomes ~0")

    # ------------------------
    # 4) Compute sweep line Ys across polygon
    # ------------------------
    ys = [p[1] for p in poly_rot]
    y_min = min(ys) - margin_m
    y_max = max(ys) + margin_m

    # Start y at center of first swath to reduce edge miss:
    # (you can change to y_min directly if you want)
    y = y_min + 0.5 * step_y

    segments: List[Tuple[float, float, float]] = []  # (y, x_start, x_end) in rotated frame
    while y <= y_max - 0.5 * step_y + 1e-9:
        xs = _line_intersections_with_horizontal(poly_rot, y)
        # Pair intersections into segments
        for k in range(0, len(xs) - 1, 2):
            x0 = xs[k]
            x1 = xs[k + 1]
            if x1 > x0 + 1e-6:
                segments.append((y, x0, x1))
        y += step_y

    if not segments:
        return []

    # Group segments by y (each sweep line may have multiple segments if polygon concave)
    # We'll just traverse in y order and within same y traverse segments left->right.
    segments.sort(key=lambda s: (s[0], s[1]))

    # ------------------------
    # 5) Convert segments to boustrophedon waypoint list in rotated frame
    # ------------------------
    route_rot: List[Tuple[float, float]] = []
    current_dir = 1  # +1 means x increasing, -1 means decreasing

    # Optionally choose starting direction based on proximity to home
    if start_near_home:
        # Home in rotated frame is (0,0) because we used home as NED origin
        # Find first segment endpoint closer to (0,0)
        y0, xa, xb = segments[0]
        pA = (xa, y0)
        pB = (xb, y0)
        dA = pA[0] ** 2 + pA[1] ** 2
        dB = pB[0] ** 2 + pB[1] ** 2
        current_dir = 1 if dA <= dB else -1

    last_y: Optional[float] = None
    line_segments: List[Tuple[float, float]] = []

    def _flush_line(y_line: float, segs: List[Tuple[float, float]]):
        nonlocal current_dir, route_rot
        if not segs:
            return
        # Merge or just traverse segs in order; for concave, there can be multiple separated parts.
        # We'll visit them in x order, direction-dependent.
        segs_sorted = sorted(segs, key=lambda ab: ab[0])
        if current_dir < 0:
            segs_sorted = list(reversed(segs_sorted))

        for (x0, x1) in segs_sorted:
            a = (x0, y_line)
            b = (x1, y_line)
            # go a->b or b->a depending on direction
            if current_dir > 0:
                route_rot.extend([a, b])
            else:
                route_rot.extend([b, a])

        current_dir *= -1  # flip direction for next sweep line

    for (y_line, x0, x1) in segments:
        if last_y is None:
            last_y = y_line
        if abs(y_line - last_y) > 1e-6:
            _flush_line(last_y, line_segments)
            line_segments = []
            last_y = y_line
        line_segments.append((x0, x1))
    _flush_line(last_y, line_segments)

    # Deduplicate consecutive identical points
    route_rot_dedup: List[Tuple[float, float]] = []
    for p in route_rot:
        if not route_rot_dedup or (abs(p[0] - route_rot_dedup[-1][0]) > 1e-6 or abs(p[1] - route_rot_dedup[-1][1]) > 1e-6):
            route_rot_dedup.append(p)

    # ------------------------
    # 6) Rotate back to NED, then to LLA waypoints
    # ------------------------
    waypoints_lla: List[Tuple[float, float, float]] = []
    alt_msl = home_alt_msl + altitude_agl_m

    for x_rot, y_rot in route_rot_dedup:
        n, e = _rotate_xy(x_rot, y_rot, sweep_rad)  # back to NED plane
        lat, lon, _ = ned_to_gnss(home_lat, home_lon, home_alt_msl, n, e, 0.0)
        waypoints_lla.append((lat, lon, alt_msl))

    return waypoints_lla



# def my_scan_point_finder(    rectangle_lla: List[Tuple[float, float]],
#     alt_limit_m: float,
#     fov_h_deg: float,
#     fov_v_deg: float
#     ) -> Tuple[float, float, ]:
#     """
#     First determines is rectangle wide in east or north. This determines heading.
#     Finds the total_horizantal_view_m and total_vertical_view_m at the given alt_limit_m.
#     If total_horizantal_view_m > rectangle_wide_side_m then find the optimal alt which total_horizantal_view_m == rectangle_wide_side_m
#     Else if total_vertical_view_m > rectangle_narrow_side_m then find the optimal alt which total_vertical_view_m == rectangle_narrow_side_m
#     Else horizantal_view_m = total_horizantal_view_m and vertical_view_m = total_vertical_view_m at alt_limit_m
    
#     Starting from BL corner, move to center of rectangle by adding half of wide side and half of narrow side in NED coordinates.
#     Same for other corners.

#     Then convert NED to LLA based on BL corner as home position.

#     Returns all off that.

    
#     Args:
#         rectangle_lla: List of 4 (lat, lon) tuples defining the rectangle corners
#         alt_limit_m: Maximum allowable altitude for the scan point (meters)
#         fov_h_deg: Horizontal field of view of the camera (degrees)
#         fov_v_deg: Vertical field of view of the camera (degrees)
#     Returns:
#         Tuple of (optimal_lat, optimal_lon)
#     """
import math
from typing import List, Tuple, Dict

def generate_scan_tiles_lla(
    rectangle_lla: List[Tuple[float, float]],
    alt_m: float,
    fov_h_deg: float,
    fov_v_deg: float,
    overlap: float = 0.25,
    overshoot_m: float = 0.0,
) -> List[Dict[str, object]]:
    if len(rectangle_lla) != 4:
        raise ValueError("rectangle_lla must have exactly 4 points")
    if alt_m <= 0:
        raise ValueError("alt_m must be > 0")

    overlap = max(0.0, min(0.9, overlap))
    overshoot_m = max(0.0, overshoot_m)

    # --- pick a stable reference: use centroid as NED origin for bounds ---
    lat_c = sum(p[0] for p in rectangle_lla) / 4.0
    lon_c = sum(p[1] for p in rectangle_lla) / 4.0
    alt_c = 0.0

    pts_xy = []
    for lat, lon in rectangle_lla:
        n, e, _ = gnss_to_ned(lat_c, lon_c, alt_c, lat, lon, alt_c)
        pts_xy.append((n, e))

    ns = [p[0] for p in pts_xy]
    es = [p[1] for p in pts_xy]
    n_min, n_max = min(ns), max(ns)
    e_min, e_max = min(es), max(es)

    rect_n = n_max - n_min
    rect_e = e_max - e_min
    if rect_n <= 0 or rect_e <= 0:
        raise ValueError("Degenerate rectangle bounds")

    # --- footprint size (nadir approx) ---
    half_h = math.radians(fov_h_deg) / 2.0
    half_v = math.radians(fov_v_deg) / 2.0
    tan_h = math.tan(half_h)
    tan_v = math.tan(half_v)
    if abs(tan_h) < 1e-12 or abs(tan_v) < 1e-12:
        raise ValueError("Invalid FOV (tan ~ 0)")

    footprint_w = 2.0 * alt_m * tan_h  # E width
    footprint_h = 2.0 * alt_m * tan_v  # N height

    # Ideal step (overlap controls density)
    ideal_step_e = footprint_w * (1.0 - overlap)
    ideal_step_n = footprint_h * (1.0 - overlap)
    if ideal_step_e < 1e-3 or ideal_step_n < 1e-3:
        raise ValueError("overlap too high -> step ~ 0")

    # --- overshoot expands bounds for centers ---
    half_w = footprint_w / 2.0
    half_hh = footprint_h / 2.0

    e0 = (e_min - overshoot_m) + half_w
    e1 = (e_max + overshoot_m) - half_w
    n0 = (n_min - overshoot_m) + half_hh
    n1 = (n_max + overshoot_m) - half_hh

    def _centers_cover(a0: float, a1: float, ideal_step: float) -> List[float]:
        eps = 1e-9
        if a0 > a1:
            return [(a0 + a1) / 2.0]

        span = a1 - a0
        if span <= eps:
            return [a0]

        # count so that max gap between centers <= ideal_step
        count = int(math.ceil(span / ideal_step)) + 1
        if count < 2:
            return [(a0 + a1) / 2.0]

        step = span / (count - 1)

        out = [a0 + i * step for i in range(count)]
        out[-1] = a1  # snap (float safety)

        # dedup float
        dedup = [out[0]]
        for v in out[1:]:
            if abs(v - dedup[-1]) > 1e-6:
                dedup.append(v)
        return dedup

    e_centers = _centers_cover(e0, e1, ideal_step_e)
    n_centers = _centers_cover(n0, n1, ideal_step_n)

    tiles: List[Dict[str, object]] = []
    for n_c in n_centers:          # bottom -> top
        for e_c in e_centers:      # left -> right
            c_lat, c_lon, _ = ned_to_gnss(lat_c, lon_c, alt_c, n_c, e_c, 0.0)

            corners_ne = [
                (n_c - half_hh, e_c - half_w),  # BL
                (n_c - half_hh, e_c + half_w),  # BR
                (n_c + half_hh, e_c + half_w),  # TR
                (n_c + half_hh, e_c - half_w),  # TL
            ]
            rect_lla = [ned_to_gnss(lat_c, lon_c, alt_c, n, e, 0.0)[:2] for (n, e) in corners_ne]

            tiles.append({
                "center_lla": (c_lat, c_lon),
                "rect_lla": rect_lla,
            })

    return tiles



# Gets required altitude to cover sides, can be used for vertical or horizontal.
def _required_altitude_for_width(
        fov_deg: float,
        target_width_m: float
    ) -> float:
    angle_rad = math.radians(fov_deg) / 2.0
    alt_m = (target_width_m / 2.0) / math.tan(angle_rad)
    return alt_m



def generate_scan_tiles_lla_v2(
    rectangle_lla: List[Tuple[float, float]],
    max_alt_m: float,
    fov_h_deg: float,
    fov_v_deg: float,
) -> Tuple[List[Dict[str, object]], float]:
    
    # calculate vertical side in m of LLA rectangle
    lat1, lon1 = rectangle_lla[0]
    lat2, lon2 = rectangle_lla[3]
    vertical_side_m, _ = gnss_distance(lat1, lon1, lat2, lon2)

    # calculate horizontal side in m of LLA rectangle
    lat3, lon3 = rectangle_lla[0]
    lat4, lon4 = rectangle_lla[1]
    horizontal_side_m, _ = gnss_distance(lat3, lon3, lat4, lon4)

    print(f"Rectangle sides: vertical={vertical_side_m:.2f}m, horizontal={horizontal_side_m:.2f}m")
    # Calculate required altitude. for now it just uses alt_m directly.
    required_alt_m_v = _required_altitude_for_width(fov_v_deg, vertical_side_m)
    required_alt_m_h = _required_altitude_for_width(fov_h_deg, horizontal_side_m)
    # get the lowest of 3 altitudes
    required_alt_m = min(required_alt_m_v, required_alt_m_h, max_alt_m)
    print(f"Required altitude to cover rectangle: {required_alt_m:.2f}m")


    # drones FOV footprint at required_alt_m with calculate_fov_footprint_ned
    area_m2, corners_ned = calculate_fov_footprint_ned(
        fov_h_deg=fov_h_deg,
        fov_v_deg=fov_v_deg,
        altitude=required_alt_m,
        cam_pitch_deg=0.0
    )
    
    # corners to cam_width_m and cam_height_m
    n1, e1 = corners_ned[0]  # BL
    n2, e2 = corners_ned[2]  # TR
    cam_width_m = abs(e2 - e1)
    cam_height_m = abs(n2 - n1)
    print(f"Camera footprint at {required_alt_m}m: width={cam_width_m:.2f}m, height={cam_height_m:.2f}m")

    # determine number of tiles needed in vertical and horizontal direction
    num_tiles_vertical = math.ceil(vertical_side_m / cam_height_m)
    num_tiles_horizontal = math.ceil(horizontal_side_m / cam_width_m)
    print(f"Number of tiles needed: vertical={num_tiles_vertical}, horizontal={num_tiles_horizontal}")

    # start from bottom-left corner of rectangle and continue to fill in tiles with no overlapping with ned_to_gnss
    tiles: List[Dict[str, object]] = []
    lat_start, lon_start = rectangle_lla[0]
    for i in range(num_tiles_vertical):
        for j in range(num_tiles_horizontal):
            # calculate center of each tile in NED
            n_offset = (i + 0.5) * cam_height_m
            e_offset = (j + 0.5) * cam_width_m

            # convert NED offset to LLA
            tile_lat, tile_lon, _ = ned_to_gnss(
                home_lat=lat_start,
                home_lon=lon_start,
                home_alt=0.0,
                ned_x=n_offset,
                ned_y=e_offset,
                ned_z=0.0
            )

            # calculate rectangle corners for each tile
            half_height = cam_height_m / 2.0
            half_width = cam_width_m / 2.0
            corners_ne = [
                (n_offset - half_height, e_offset - half_width),  # BL
                (n_offset - half_height, e_offset + half_width),  # BR
                (n_offset + half_height, e_offset + half_width),  # TR
                (n_offset + half_height, e_offset - half_width),  # TL
            ]
            rect_lla = [ned_to_gnss(lat_start, lon_start, 0.0, n, e, 0.0)[:2] for (n, e) in corners_ne]

            tiles.append({
                "center_lla": (tile_lat, tile_lon),
                "rect_lla": rect_lla,
            })
    return tiles, required_alt_m