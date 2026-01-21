#!/usr/bin/env python3
"""
UAV Control (VSD-Equivalent Autonomy)

- Subscribes to detections from video_stream_detector
- Uses MAVROS telemetry (GNSS + compass heading + rel_alt) for geolocation
- Geolocates detections with EXACT same math as VideoStreamDetector:
    pixel -> angle -> ground offset (N/E) -> NED->GNSS
- Builds tour using astar_tour(origin, targets) (mask/index) EXACT like VSD
- Publishes route setpoints to MAVROS:
    /mavros/setpoint_position/global
    /mavros/setpoint_raw/global
- Route behavior EXACT like VSD:
    - ROUTE_RATE_HZ, ROUTE_LOITER_S, ROUTE_REACH_THRESH_M, ROUTE_TIMEOUT_S
    - ROUTE_VISIT_ALT_M for target visits
    - At reached WP (except first/origin): wait 2s, circle for 20s radius 5m
"""

import json
import math
import threading
import time
from dataclasses import dataclass
from typing import List, Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from std_msgs.msg import String, Float64
from sensor_msgs.msg import NavSatFix
from geometry_msgs.msg import PoseStamped, PolygonStamped
from geographic_msgs.msg import GeoPoseStamped
from mavros_msgs.msg import State, GlobalPositionTarget
from mavros_msgs.srv import SetMode
from std_srvs.srv import SetBool
from common_utils.geo_utils import generate_scan_tiles_lla_v2

# ---------------------------------------------------------------------------
# VSD calibration constants (BIREBIR)
# ---------------------------------------------------------------------------

EARTH_RADIUS_M = 6371000.0
DEG_TO_RAD = math.pi / 180.0
RAD_TO_DEG = 180.0 / math.pi

DEFAULT_HORIZONTAL_FOV = 114.59  # deg
DEFAULT_VERTICAL_FOV = 99.23     # deg

CAMERA_CENTER_OFFSET_X = 0.0
CAMERA_CENTER_OFFSET_Y = 0.0

HORIZONTAL_ANGLE_CORRECTION = 1.0
VERTICAL_ANGLE_CORRECTION = 1.0

NED_Z_OFFSET = 0.0
HEADING_OFFSET_DEG = 0.0

ROUTE_RATE_HZ = 2.0
ROUTE_LOITER_S = 3.0
ROUTE_REACH_THRESH_M = 3.0
ROUTE_REACH_ALT_THRESH_M = 1.0
ROUTE_TIMEOUT_S = 165.0
ROUTE_VISIT_ALT_M = 2.0


# ---------------------------------------------------------------------------
# Helper functions (VSD BIREBIR)
# ---------------------------------------------------------------------------

def quaternion_to_euler(quat) -> Tuple[float, float, float]:
    """Quaternion -> (roll, pitch, yaw) in degrees. (VSD style)"""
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


def ned_to_gnss(home_lat, home_lon, home_alt, ned_x, ned_y, ned_z):
    """NED (North-East-Down) -> GNSS (lat/lon/alt). (VSD BIREBIR)"""
    lat_rad = home_lat * DEG_TO_RAD
    e2 = 0.00669437999014132  # WGS84 excentricity^2

    M = EARTH_RADIUS_M * (1 - e2) / (1 - e2 * math.sin(lat_rad) ** 2) ** 1.5
    N = EARTH_RADIUS_M / math.sqrt(1 - e2 * math.sin(lat_rad) ** 2)

    dlat = ned_x / M
    dlon = ned_y / (N * math.cos(lat_rad))
    dalt = -ned_z

    target_lat = home_lat + dlat * RAD_TO_DEG
    target_lon = home_lon + dlon * RAD_TO_DEG
    target_alt = home_alt + dalt
    return target_lat, target_lon, target_alt


def gnss_distance(lat1, lon1, lat2, lon2):
    """Distance + bearing. (VSD BIREBIR)"""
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


def astar_tour(start, targets, end=None):
    """Küçük hedef setleri için A* tur planı. start -> targets -> end (varsayılan start'a dönüş)."""
    if not targets:
        return [], 0.0

    import heapq

    nodes = [start] + targets  # 0: start, 1..n targets
    n = len(nodes)
    goal_mask = (1 << n) - 1

    def dist_idx(i, j):
        return gnss_distance(nodes[i][0], nodes[i][1], nodes[j][0], nodes[j][1])[0]

    def dist_to_end(i):
        if end is None:
            return dist_idx(i, 0)
        return gnss_distance(nodes[i][0], nodes[i][1], end[0], end[1])[0]

    def h(mask, idx):
        return 0.0  # simple heuristic

    start_state = (1 << 0, 0)
    pq = [(0.0 + h(*start_state), 0.0, start_state, [])]  # f, g, state, path_indices (targets)
    visited = {}

    while pq:
        f, g, (mask, idx), path = heapq.heappop(pq)
        if visited.get((mask, idx), 1e9) <= g:
            continue
        visited[(mask, idx)] = g

        if mask == goal_mask:
            g_back = g + dist_to_end(idx)
            ordered_targets = [nodes[i] for i in path]
            return ordered_targets, g_back

        for j in range(1, n):
            if mask & (1 << j):
                continue
            g2 = g + dist_idx(idx, j)
            m2 = mask | (1 << j)
            path2 = path + [j]
            f2 = g2 + h(m2, j)
            heapq.heappush(pq, (f2, g2, (m2, j), path2))

    return [], 0.0


# ---------------------------------------------------------------------------
# Data containers
# ---------------------------------------------------------------------------

@dataclass
class Detection:
    x1: int
    y1: int
    x2: int
    y2: int
    conf: float
    cls_id: int
    cls_name: Optional[str] = None
    yaw_deg: Optional[float] = None
    text: Optional[str] = None
    text_conf: Optional[float] = None


@dataclass
class GeolocatedDetection:
    detection: Detection
    lat: float
    lon: float
    distance_m: float
    bearing_deg: float
    north_offset: float
    east_offset: float
    target_heading_deg: Optional[float] = None


# ---------------------------------------------------------------------------
# Node
# ---------------------------------------------------------------------------

class UAVControlNode(Node):
    def __init__(self):
        super().__init__("uav_control")

        # --- State / telemetry ---
        self.state_armed = False
        self.state_mode = "UNKNOWN"
        self.state_connected = False

        self.gnss_lat = 0.0
        self.gnss_lon = 0.0
        self.gnss_alt = 0.0
        self.gnss_ready = False

        self.heading_deg: Optional[float] = None
        self.rel_alt: Optional[float] = None

        self.last_pose: Optional[PoseStamped] = None

        # --- Detections ---
        self.detections_lock = threading.Lock()
        self.latest_detections: List[Detection] = []
        self.frame_shape: Optional[Tuple[int, int]] = None
        self.last_detections_ts = 0.0

        # --- Target plate search ---
        self.target_plate: Optional[str] = None
        self.target_plate_found: bool = False
        self.target_plate_found_location: Optional[Tuple[float, float]] = None

        # --- VSD calibration params (defaults SAME) ---
        self.horizontal_fov = DEFAULT_HORIZONTAL_FOV
        self.vertical_fov = DEFAULT_VERTICAL_FOV
        self.camera_offset_x = CAMERA_CENTER_OFFSET_X
        self.camera_offset_y = CAMERA_CENTER_OFFSET_Y
        self.h_angle_correction = HORIZONTAL_ANGLE_CORRECTION
        self.v_angle_correction = VERTICAL_ANGLE_CORRECTION
        self.ned_z_offset = NED_Z_OFFSET
        self.heading_offset = HEADING_OFFSET_DEG

        # --- Route / control (VSD defaults SAME) ---
        self.follow_route = False
        self.route_thread: Optional[threading.Thread] = None
        self.route_rate_hz = ROUTE_RATE_HZ
        self.route_loiter_s = ROUTE_LOITER_S
        self.route_reach_thresh_m = ROUTE_REACH_THRESH_M
        self.route_reach_alt_thresh_m = ROUTE_REACH_ALT_THRESH_M
        self.route_timeout_s = ROUTE_TIMEOUT_S
        self.route_visit_alt = ROUTE_VISIT_ALT_M
        self.enable_transit_hop = False  # TRANSIT HOP DEVRE DISI: uzun mesafe segmentlerde ekstra tırmanma uygulanmasın
        self.reach_confirm_steps = 3  # kaç ardışık ölçümde reach şartı sağlanırsa "reached" sayalım
        self.yolo_enabled_state: Optional[bool] = None
        self.yaw_est_enabled_state: Optional[bool] = None
        self.ocr_enabled_state: Optional[bool] = None
        self.suppress_geolocated_publish = False
        self.scan_in_progress: bool = False
        self.scan_car_candidates: List[GeolocatedDetection] = []
        self.scanned_cars: List[GeolocatedDetection] = []

        # --- pubs ---
        self.route_pub = self.create_publisher(GeoPoseStamped, "/mavros/setpoint_position/global", 10)
        self.route_raw_pub = self.create_publisher(GlobalPositionTarget, "/mavros/setpoint_raw/global", 10)
        self.geolocated_pub = self.create_publisher(String, "uav_control/geolocated_detections", 10)
        self.route_state_pub = self.create_publisher(String, "uav_control/route_state", 10)
        self.car_pub = self.create_publisher(String, "uav_control/car_detections", 10)
        self.gimbal_cmd_pub = self.create_publisher(String, "uav_control/gimbal_cmd", 10)
        self.target_plate_found_pub = self.create_publisher(String, "uav_control/target_plate_found", 10)

        # --- subs ---
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.create_subscription(State, "/mavros/state", self._state_cb, qos)
        self.create_subscription(NavSatFix, "/mavros/global_position/global", self._gnss_cb, qos)
        self.create_subscription(Float64, "/mavros/global_position/compass_hdg", self._heading_cb, qos)
        self.create_subscription(Float64, "/mavros/global_position/rel_alt", self._rel_alt_cb, qos)
        self.create_subscription(PoseStamped, "/mavros/local_position/pose", self._pose_cb, qos)

        self.create_subscription(String, "video_stream_detector/detections", self._detections_cb, 10)
        self.create_subscription(PolygonStamped, "mission/area", self._mission_area_cb, 10)
        self.create_subscription(String, "uav_control/target_plate", self._target_plate_cb, 10)

        # --- services ---
        self.travel_cars_srv = self.create_service(SetBool, "uav_control/travel_cars", self._handle_travel_cars)
        self.cancel_mission_srv = self.create_service(SetBool, "uav_control/cancel_mission", self._handle_cancel_mission)

        # Scan/YOLO integrations
        self.travel_scan_srv = self.create_service(SetBool, "uav_control/travel_scan", self._handle_travel_scan)
        self.yolo_client = self.create_client(SetBool, "video_stream_detector/enable_yolo")
        self.yaw_est_client = self.create_client(SetBool, "video_stream_detector/enable_yaw_estimation")
        self.ocr_client = self.create_client(SetBool, "video_stream_detector/enable_ocr")

        # Scan tiling state
        self.scan_tiles: List[Tuple[float, float]] = []
        self.scan_alt_agl: float = ROUTE_VISIT_ALT_M
        self.auto_start_scan_pending: bool = False
        self.scan_geolocated_records: List[Tuple[int, List[GeolocatedDetection]]] = []
        self.scan_all_geolocated: List[GeolocatedDetection] = []
        self.scan_origin: Optional[Tuple[float, float]] = None
        self.scan_origin_alt: Optional[float] = None
        self.scan_area_bounds: Optional[Tuple[float, float, float, float]] = None  # lat_min, lat_max, lon_min, lon_max
        self.active_route_source: Optional[str] = None
        self.car_detections: List[GeolocatedDetection] = []
        self.home_lla: Optional[Tuple[float, float, float]] = None

        # --- mavros clients ---
        self.set_mode_client = self.create_client(SetMode, "/mavros/set_mode")

        self.get_logger().info("UAV Control initialized (VSD-equivalent geolocation + route)")

    # --------------------------
    # Telemetry callbacks
    # --------------------------

    def _state_cb(self, msg: State):
        self.state_armed = bool(msg.armed)
        self.state_mode = msg.mode or "UNKNOWN"
        self.state_connected = bool(msg.connected)

    def _gnss_cb(self, msg: NavSatFix):
        self.gnss_lat = float(msg.latitude)
        self.gnss_lon = float(msg.longitude)
        self.gnss_alt = float(msg.altitude)
        if not self.gnss_ready and (abs(self.gnss_lat) > 1e-7 or abs(self.gnss_lon) > 1e-7):
            self.gnss_ready = True
            self.home_lla = (self.gnss_lat, self.gnss_lon, self.gnss_alt)
            self.get_logger().info(
                f"GNSS ready: lat={self.gnss_lat:.6f}, lon={self.gnss_lon:.6f}, alt={self.gnss_alt:.1f}"
            )
            # If a scan auto-start is pending, start it now
            if self.auto_start_scan_pending and self.scan_tiles:
                self.get_logger().info("GNSS ready -> starting pending scan route")
                self.auto_start_scan_pending = False
                self._start_scan_from_tiles()

    def _heading_cb(self, msg: Float64):
        try:
            self.heading_deg = float(msg.data)
        except Exception:
            pass

    def _rel_alt_cb(self, msg: Float64):
        try:
            self.rel_alt = float(msg.data)
        except Exception:
            pass

    def _pose_cb(self, msg: PoseStamped):
        self.last_pose = msg
        # yaw is not used for geo; VSD uses compass_hdg. keep for debug if needed.
        try:
            quaternion_to_euler(msg.pose.orientation)
        except Exception:
            pass

    def _target_plate_cb(self, msg: String):
        """Receive target plate from map_server."""
        try:
            data = json.loads(msg.data)
            plate = data.get("plate")
            if plate:
                self.target_plate = plate.strip().upper()
                self.target_plate_found = False
                self.target_plate_found_location = None
                self.get_logger().info(f"Target plate set: {self.target_plate}")
            else:
                self.target_plate = None
                self.target_plate_found = False
                self.target_plate_found_location = None
                self.get_logger().info("Target plate cleared")
        except Exception as e:
            self.get_logger().warning(f"Failed to parse target plate: {e}")

    def _check_target_plate(self, plate_text: str, lat: float, lon: float) -> bool:
        """Check if detected plate matches target plate. If match, trigger RTL."""
        if not self.target_plate or not plate_text:
            return False

        # Normalize both for comparison
        detected = plate_text.strip().upper().replace(" ", "")
        target = self.target_plate.strip().upper().replace(" ", "")

        if detected == target:
            self.get_logger().info(f"🎯 TARGET PLATE FOUND: {detected} at ({lat:.6f}, {lon:.6f})")
            self.target_plate_found = True
            self.target_plate_found_location = (lat, lon)

            # Publish found event
            self._publish_target_plate_found(detected, lat, lon)

            # Stop current mission and return home
            self._trigger_rtl_on_plate_found()

            return True
        return False

    def _normalize_plate_text(self, text: Optional[str]) -> Optional[str]:
        """Upper-case plate text and strip spaces for consistent comparisons."""
        if not text:
            return None
        normalized = "".join(text.strip().upper().split())
        return normalized if len(normalized) >= 3 else None

    def _select_plate_candidate(
        self, candidates: List[Tuple[str, Optional[float]]], min_votes: int = 2, min_conf_single: float = 0.55
    ) -> Tuple[Optional[str], str]:
        """
        Pick a plate string from collected OCR hits.
        Prefers majority vote; if not available, falls back to highest confidence above threshold.
        Returns (plate_text, reason_key).
        """
        stats = {}
        for raw, conf in candidates:
            norm = self._normalize_plate_text(raw)
            if not norm:
                continue
            entry = stats.setdefault(norm, {"count": 0, "best_conf": -1.0, "best_raw": norm})
            entry["count"] += 1
            c_val = conf if conf is not None else 0.0
            if c_val > entry["best_conf"]:
                entry["best_conf"] = c_val
                entry["best_raw"] = raw.strip()

        if not stats:
            return None, "no_valid"

        # Majority vote first
        majority_plate, majority_meta = max(stats.items(), key=lambda kv: (kv[1]["count"], kv[1]["best_conf"]))
        if majority_meta["count"] >= min_votes:
            return majority_plate, f"majority_{majority_meta['count']}"

        # Fallback to highest confidence above threshold
        conf_plate, conf_meta = max(stats.items(), key=lambda kv: kv[1]["best_conf"])
        if conf_meta["best_conf"] >= min_conf_single:
            return conf_plate, f"conf_{conf_meta['best_conf']:.2f}"

        return None, "below_threshold"

    def _publish_target_plate_found(self, plate: str, lat: float, lon: float):
        """Publish target plate found event."""
        try:
            msg = String()
            msg.data = json.dumps({
                "type": "target_plate_found",
                "plate": plate,
                "lat": lat,
                "lon": lon,
                "timestamp": time.time()
            })
            self.target_plate_found_pub.publish(msg)
            self.get_logger().info(f"Published target_plate_found: {plate}")
        except Exception as e:
            self.get_logger().warning(f"Failed to publish target plate found: {e}")

    def _trigger_rtl_on_plate_found(self):
        """Stop current route and return to home when target plate is found."""
        self.follow_route = False
        self._publish_route_state([], current_index=0, active=False, source="target_plate_found")
        
        if self.home_lla is None:
            self.get_logger().warning("Cannot RTL: Home location not set")
            return
        
        home_lat, home_lon, home_alt = self.home_lla
        target_alt = float(self.rel_alt) if self.rel_alt is not None and self.rel_alt > 10 else 15.0
        
        def _return_home():
            try:
                self.get_logger().info(f"🏠 Returning home after finding target plate...")
                for _ in range(50):
                    if not rclpy.ok():
                        break
                    self._publish_setpoint(home_lat, home_lon, target_alt)
                    time.sleep(0.2)
                self.get_logger().info("Target plate found -> Home setpoint sent")
            except Exception as e:
                self.get_logger().warning(f"RTL error: {e}")
        
        threading.Thread(target=_return_home, daemon=True).start()

    # --------------------------
    # Detections callback
    # --------------------------

    def _detections_cb(self, msg: String):
        """
        Expected (same as your old VSD-json publisher):
        {
          "frame_shape": [h, w],
          "detections": [
            {"x1":..,"y1":..,"x2":..,"y2":..,"conf":..,"cls_id":..,"cls_name":..}
          ]
        }
        """
        try:
            data = json.loads(msg.data)

            fs = data.get("frame_shape", None)
            if isinstance(fs, list) and len(fs) >= 2:
                h = int(fs[0])
                w = int(fs[1])
                self.frame_shape = (h, w)

            dets = []
            for d in data.get("detections", []):
                yaw_val = d.get("yaw_deg", None)
                yaw_parsed = float(yaw_val) if yaw_val is not None else None
                dets.append(
                    Detection(
                        x1=int(d["x1"]),
                        y1=int(d["y1"]),
                        x2=int(d["x2"]),
                        y2=int(d["y2"]),
                        conf=float(d["conf"]),
                        cls_id=int(d["cls_id"]),
                        cls_name=d.get("cls_name"),
                        yaw_deg=yaw_parsed,
                        text=d.get("text"),
                        text_conf=float(d["text_conf"]) if "text_conf" in d else None,
                    )
                )

            with self.detections_lock:
                self.latest_detections = dets
                self.last_detections_ts = time.time()

        except Exception as e:
            self.get_logger().warning(f"Failed to parse detections: {e}")

    # --------------------------
    # Mission area callback -> generate scan tiles
    # --------------------------

    def _mission_area_cb(self, msg: PolygonStamped):
        try:
            # new mission -> clear persistent car list and reset target plate status
            self._reset_car_detections()
            self.target_plate_found = False
            self.target_plate_found_location = None

            pts = list(msg.polygon.points)
            if len(pts) < 4:
                self.get_logger().warning("Mission area requires at least 4 points (axis-aligned rectangle)")
                return

            coords = [(float(p.x), float(p.y)) for p in pts]
            lats = [c[0] for c in coords]
            lons = [c[1] for c in coords]
            lat_min, lat_max = min(lats), max(lats)
            lon_min, lon_max = min(lons), max(lons)
            rectangle_lla = [
                (lat_min, lon_min),
                (lat_min, lon_max),
                (lat_max, lon_max),
                (lat_max, lon_min),
            ]

            alt_agl = float(pts[0].z) if pts else float(self.route_visit_alt)

            tiles = generate_scan_tiles_lla_v2(
                rectangle_lla=rectangle_lla,
                max_alt_m=alt_agl,
                fov_h_deg=self.horizontal_fov,
                fov_v_deg=self.vertical_fov,
            )

            # Unpack tiles and suggested altitude
            if isinstance(tiles, tuple):
                tiles, suggested_alt = tiles
                self.scan_alt_agl = float(suggested_alt)
            else:
                self.scan_alt_agl = float(alt_agl)

            # Store for scan route usage
            self.scan_tiles = []
            self.scan_area_bounds = (lat_min, lat_max, lon_min, lon_max)

            self.get_logger().info(f"Mission area received -> {len(tiles)} tarama noktası üretildi (suggested_alt={self.scan_alt_agl}m)")
            for idx, t in enumerate(tiles, start=1):
                center_lat, center_lon = t.get("center_lla", (None, None))
                if center_lat is None:
                    continue
                self.scan_tiles.append((float(center_lat), float(center_lon)))
                self.get_logger().info(f"Tile {idx:03d}: center=({center_lat:.6f}, {center_lon:.6f})")

            # If GNSS ready, start scan immediately. Otherwise, defer until GNSS becomes ready.
            if self.gnss_ready and self.scan_tiles:
                self.get_logger().info("Starting scan route now (GNSS ready).")
                self._start_scan_from_tiles()
            else:
                self.auto_start_scan_pending = True
                self.get_logger().info("Scan tiles stored. GNSS not ready yet; will auto-start when ready.")

        except Exception as e:
            self.get_logger().warning(f"Mission area parse/generate failed: {e}")

    def _start_scan_from_tiles(self):
        try:
            if not self.scan_tiles:
                self.get_logger().warning("No scan tiles to start from")
                return
            if not self.gnss_ready:
                self.get_logger().warning("GNSS not ready; cannot start scan")
                return

            origin = (self.gnss_lat, self.gnss_lon)
            targets = list(self.scan_tiles)
            ordered, _len = astar_tour(origin, targets)
            if not ordered:
                self.get_logger().warning("A* tour failed for scan tiles")
                return

            # Log concise plan info
            self.get_logger().info(f"[SCAN] Planned route: {len(ordered)} waypoints (yaw=0 during transit)")

            # Start actual scan route executor
            self._start_scan_route_follow(ordered, alt_agl=float(self.scan_alt_agl))
        except Exception as e:
            self.get_logger().warning(f"Start scan from tiles failed: {e}")

    # --------------------------
    # VSD-equivalent geolocation core
    # --------------------------

    def _pixel_to_ground_offset(self, cx: float, cy: float, heading_deg: float, altitude: float) -> Tuple[float, float, float, float]:
        """
        EXACT VSD logic:
          - cx_corrected = cx - camera_offset_x
          - cy_corrected = cy - camera_offset_y
          - normalize to [-1..1] with half-width/height
          - h_angle_rad = atan(cx_norm * tan(hfov/2))
          - v_angle_rad = atan(cy_norm * tan(vfov/2))
          - apply corrections
          - east_cam = altitude * tan(h_angle_rad)
          - north_cam = -altitude * tan(v_angle_rad + radians(0))
          - rotate by heading+offset
        """
        if self.frame_shape is None:
            raise RuntimeError("frame_shape missing")
        h, w = self.frame_shape[:2]

        cx_corrected = cx - self.camera_offset_x
        cy_corrected = cy - self.camera_offset_y

        cx_norm = (cx_corrected - w / 2.0) / (w / 2.0)
        cy_norm = (cy_corrected - h / 2.0) / (h / 2.0)

        h_angle_rad = math.atan(cx_norm * math.tan(math.radians(self.horizontal_fov / 2.0)))
        v_angle_rad = math.atan(cy_norm * math.tan(math.radians(self.vertical_fov / 2.0)))

        h_angle_rad *= self.h_angle_correction
        v_angle_rad *= self.v_angle_correction

        east_cam = altitude * math.tan(h_angle_rad)
        north_cam = -altitude * math.tan(v_angle_rad + math.radians(0))  # pitch correction placeholder (VSD has +0)

        heading_corrected = heading_deg + self.heading_offset
        heading_rad = math.radians(heading_corrected)
        north = north_cam * math.cos(heading_rad) - east_cam * math.sin(heading_rad)
        east = north_cam * math.sin(heading_rad) + east_cam * math.cos(heading_rad)
        return north, east, h_angle_rad, v_angle_rad

    def _compute_target_heading(self, detection_yaw_deg: Optional[float], drone_heading_deg: float) -> Optional[float]:
        """Convert detection yaw (camera frame) to world heading using drone heading."""
        if detection_yaw_deg is None:
            return None
        heading = (float(drone_heading_deg) + float(detection_yaw_deg) + float(self.heading_offset)) % 360.0
        return heading

    def geolocate_detections(
        self,
        publish: bool = True,
        filter_to_cars: bool = False,
        attach_plate_to_cars: bool = False,
        add_to_car_list: bool = True,
        min_conf: Optional[float] = None,
    ) -> List[GeolocatedDetection]:
        if filter_to_cars and min_conf is None:
            min_conf = 0.65
        # readiness checks same spirit as VSD
        if not self.gnss_ready:
            self.get_logger().warning("GNSS not ready")
            return []
        if self.heading_deg is None:
            self.get_logger().warning("Heading not ready")
            return []
        if self.rel_alt is None or self.rel_alt < 0.1:
            self.get_logger().warning("Relative altitude not ready")
            return []
        if self.frame_shape is None or len(self.frame_shape) < 2:
            self.get_logger().warning("Frame shape not ready")
            return []

        with self.detections_lock:
            dets = list(self.latest_detections)
        if min_conf is not None:
            threshold = float(min_conf)
            filtered = []
            for d in dets:
                name = (d.cls_name or "").lower()
                if d.conf >= threshold or "plate" in name:
                    filtered.append(d)
            dets = filtered

        if not dets:
            return []

        origin_lat, origin_lon, origin_alt = self.gnss_lat, self.gnss_lon, self.gnss_alt
        heading = float(self.heading_deg)
        drone_alt = float(self.rel_alt)  # VSD: rel_alt used for ground intersection

        out: List[GeolocatedDetection] = []
        for det in dets:
            x1, y1, x2, y2 = det.x1, det.y1, det.x2, det.y2
            cx = (x1 + x2) / 2.0
            cy = (y1 + y2) / 2.0

            north_offset, east_offset, h_ang, v_ang = self._pixel_to_ground_offset(cx, cy, heading, drone_alt)
            target_heading = self._compute_target_heading(det.yaw_deg, heading)

            target_lat, target_lon, _ = ned_to_gnss(
                origin_lat, origin_lon, origin_alt,
                north_offset, east_offset, self.ned_z_offset
            )
            dist_m, brg_deg = gnss_distance(origin_lat, origin_lon, target_lat, target_lon)

            out.append(
                GeolocatedDetection(
                    detection=det,
                    lat=target_lat,
                    lon=target_lon,
                    distance_m=dist_m,
                    bearing_deg=brg_deg,
                    north_offset=north_offset,
                    east_offset=east_offset,
                    target_heading_deg=target_heading,
                )
            )

        if filter_to_cars:
            out = self._filter_car_geos(out)

        cars = self._filter_car_geos(out)
        if cars and add_to_car_list:
            self._add_car_geos(cars)
        if attach_plate_to_cars:
            self._attach_plates_to_cars(out)
        if publish and not self.suppress_geolocated_publish:
            self._publish_geolocated(out, reset=False)
        return out

    def _publish_geolocated(self, geos: List[GeolocatedDetection], reset: bool = False):
        try:
            msg = String()
            msg.data = json.dumps({
                "type": "geolocated_detections",
                "timestamp": time.time(),
                "reset": bool(reset),
                "origin": {"lat": self.gnss_lat, "lon": self.gnss_lon, "alt": self.gnss_alt},
                "heading_deg": self.heading_deg,
                "rel_alt": self.rel_alt,
                "detections": [
                    {
                        "lat": g.lat,
                        "lon": g.lon,
                        "distance_m": g.distance_m,
                        "bearing_deg": g.bearing_deg,
                        "north_offset": g.north_offset,
                        "east_offset": g.east_offset,
                        "target_heading_deg": g.target_heading_deg,
                        "yaw_deg": g.detection.yaw_deg,
                        "conf": g.detection.conf,
                        "cls_id": g.detection.cls_id,
                        "cls_name": g.detection.cls_name,
                        "text": g.detection.text,
                        "text_conf": g.detection.text_conf,
                    }
                    for g in geos
                ],
            })
            self.geolocated_pub.publish(msg)
        except Exception:
            pass

    def _publish_route_state(self, waypoints: List[Tuple[float, float, float]], current_index: int, active: bool, source: str, visited_indices: Optional[set] = None):
        """Publish current route for visualization consumers (map_server/frontend).
        
        Args:
            waypoints: Full list of all waypoints in the route
            current_index: Index of the waypoint currently being navigated to
            active: Whether the route is currently being followed
            source: Source identifier for the route
            visited_indices: Set of indices that have been visited (will be marked as is_visited=True)
        """
        if visited_indices is None:
            visited_indices = set()
        try:
            payload = {
                "type": "uav_route_state",
                "timestamp": time.time(),
                "source": source,
                "active": bool(active),
                "current_index": int(current_index),
                "waypoints": [
                    {
                        "lat": float(lat), 
                        "lon": float(lon), 
                        "alt": float(alt),
                        "is_visited": i in visited_indices
                    }
                    for i, (lat, lon, alt) in enumerate(waypoints)
                ],
            }
            msg = String()
            msg.data = json.dumps(payload)
            self.route_state_pub.publish(msg)
        except Exception as e:
            self.get_logger().debug(f"Route state publish failed: {e}")

    def _publish_car_detections(self, reset: bool = False):
        try:
            payload = {
                "type": "car_detections",
                "timestamp": time.time(),
                "reset": bool(reset),
                "cars": [
                    {
                        "lat": g.lat,
                        "lon": g.lon,
                        "distance_m": g.distance_m,
                        "bearing_deg": g.bearing_deg,
                        "target_heading_deg": g.target_heading_deg,
                        "yaw_deg": g.detection.yaw_deg,
                        "conf": g.detection.conf,
                        "cls_id": g.detection.cls_id,
                        "cls_name": g.detection.cls_name,
                        "text": g.detection.text,
                        "text_conf": g.detection.text_conf,
                    }
                    for g in self.car_detections
                ],
                "scanned": [
                    {
                        "lat": g.lat,
                        "lon": g.lon,
                        "distance_m": g.distance_m,
                        "bearing_deg": g.bearing_deg,
                        "target_heading_deg": g.target_heading_deg,
                        "yaw_deg": g.detection.yaw_deg,
                        "conf": g.detection.conf,
                        "cls_id": g.detection.cls_id,
                        "cls_name": g.detection.cls_name,
                        "text": g.detection.text,
                        "text_conf": g.detection.text_conf,
                    }
                    for g in self.scanned_cars
                ],
            }
            msg = String()
            msg.data = json.dumps(payload)
            self.car_pub.publish(msg)
        except Exception as e:
            self.get_logger().debug(f"Car detection publish failed: {e}")

    def _reset_car_detections(self):
        self.car_detections = []
        self.scanned_cars = []
        self.scan_car_candidates = []
        self._publish_car_detections(reset=True)

    def _set_gimbal_pitch(self, pitch_deg: float):
        """Request map_server to set gimbal pitch (deg). Positive up, negative down."""
        try:
            msg = String()
            msg.data = json.dumps({"type": "gimbal_set", "pitch": float(pitch_deg)})
            self.gimbal_cmd_pub.publish(msg)
        except Exception:
            self.get_logger().debug("Failed to publish gimbal command")

    def _add_car_geos(self, geos: List[GeolocatedDetection]):
        """Merge new car detections into persistent list with simple positional dedup. Filter to scan area."""
        added = False
        for g in geos:
            if not g.lat or not g.lon:
                continue
            # Filter: only add if inside scan area (when scan_area_bounds is set)
            if not self._is_inside_scan_area(g.lat, g.lon):
                continue
            duplicate = False
            for existing in self.car_detections:
                dist, _ = gnss_distance(existing.lat, existing.lon, g.lat, g.lon)
                if dist < 2.0:  # treat as same car if within 2m
                    duplicate = True
                    break
            if not duplicate:
                self.car_detections.append(g)
                added = True
        if added:
            self._publish_car_detections(reset=False)

    def _attach_plates_to_cars(self, geos: List[GeolocatedDetection]):
        """Attach plate text to nearest car (pending or scanned) if within ~6m. Also check for target plate."""
        updated = False
        for g in geos:
            name = (g.detection.cls_name or "").lower()
            has_plate = ("plate" in name) or bool(g.detection.text)
            if not has_plate:
                continue

            # Check if this is the target plate we're looking for
            if g.detection.text and not self.target_plate_found:
                if self._check_target_plate(g.detection.text, g.lat, g.lon):
                    # Target plate found! RTL triggered in _check_target_plate
                    continue

            best = None
            best_dist = 6.0  # slightly wider tolerance to handle geo noise during close passes
            pools = [(self.car_detections, False), (self.scanned_cars, True)]
            for pool, _ in pools:
                for car in pool:
                    dist, _ = gnss_distance(g.lat, g.lon, car.lat, car.lon)
                    if dist <= best_dist:
                        best_dist = dist
                        best = car
            if best:
                if g.detection.text:
                    plate_norm = self._normalize_plate_text(g.detection.text)
                    if plate_norm:
                        best.detection.text = plate_norm
                        if g.detection.text_conf is not None:
                            prev_conf = best.detection.text_conf or 0.0
                            best.detection.text_conf = max(prev_conf, g.detection.text_conf)
                        updated = True

                    # Also check target plate on the attached car
                    if not self.target_plate_found:
                        self._check_target_plate(best.detection.text, best.lat, best.lon)

        if updated:
            self._publish_car_detections(reset=False)

    def _add_scan_candidates(self, geos: List[GeolocatedDetection]):
        """Collect scan-time car detections (dedup), filtering to scan area only."""
        for g in geos:
            if not g.lat or not g.lon:
                continue
            # Filter: only add if inside scan area
            if not self._is_inside_scan_area(g.lat, g.lon):
                self.get_logger().debug(f"[SCAN] Skipping car outside scan area: ({g.lat:.6f}, {g.lon:.6f})")
                continue
            duplicate = False
            for existing in self.scan_car_candidates:
                dist, _ = gnss_distance(existing.lat, existing.lon, g.lat, g.lon)
                if dist < 2.0:
                    duplicate = True
                    break
            if not duplicate:
                self.scan_car_candidates.append(g)
        # expose candidates to UI as current pending list
        self.car_detections = list(self.scan_car_candidates)
        self._publish_car_detections(reset=False)

    def _set_cars_to_go(self, cars: List[GeolocatedDetection], reset: bool = True):
        """Replace pending car list with provided set and publish."""
        self.car_detections = list(cars)
        self._publish_car_detections(reset=reset)

    def _mark_car_scanned(self, lat: float, lon: float, plate: Optional[str] = None, plate_conf: Optional[float] = None):
        """Move a car from pending list to scanned list and publish updates."""
        match_idx = None
        for idx, car in enumerate(self.car_detections):
            dist, _ = gnss_distance(lat, lon, car.lat, car.lon)
            if dist <= 5.0:
                match_idx = idx
                break
        if match_idx is not None:
            car = self.car_detections.pop(match_idx)
        else:
            dummy_det = Detection(
                x1=0, y1=0, x2=0, y2=0, conf=1.0, cls_id=2, cls_name="car_scanned"
            )
            car = GeolocatedDetection(
                detection=dummy_det,
                lat=lat,
                lon=lon,
                distance_m=0.0,
                bearing_deg=0.0,
                north_offset=0.0,
                east_offset=0.0,
                target_heading_deg=None,
            )
        if plate:
            norm_plate = self._normalize_plate_text(plate)
            car.detection.text = norm_plate or plate
            car.detection.text_conf = plate_conf
        self.scanned_cars.append(car)
        self._publish_car_detections(reset=False)

    def _clear_scan_candidates(self):
        self.scan_car_candidates = []

    def _record_car_waypoint(self, lat: float, lon: float):
        """Add waypoint location as a confirmed car after circling it."""
        try:
            # use current GNSS for distance/bearing context
            dist, brg = gnss_distance(self.gnss_lat, self.gnss_lon, lat, lon) if self.gnss_ready else (0.0, 0.0)
            dummy_det = Detection(
                x1=0, y1=0, x2=0, y2=0,
                conf=1.0,
                cls_id=2,
                cls_name="car_waypoint",
            )
            geo = GeolocatedDetection(
                detection=dummy_det,
                lat=lat,
                lon=lon,
                distance_m=dist,
                bearing_deg=brg,
                north_offset=0.0,
                east_offset=0.0,
            )
            self._add_car_geos([geo])
        except Exception:
            pass

    def _is_inside_scan_area(self, lat: float, lon: float) -> bool:
        if not self.scan_area_bounds:
            return True
        lat_min, lat_max, lon_min, lon_max = self.scan_area_bounds
        return (lat_min <= lat <= lat_max) and (lon_min <= lon <= lon_max)

    def _log_scan_geolocations(self):
        """Print collected geolocated detections for scan points."""
        try:
            if not self.scan_geolocated_records:
                self.get_logger().info("[SCAN] No geolocated detections recorded during scan route.")
                return

            self.get_logger().info("[SCAN] Geolocated detections collected during scan:")
            for wp_idx, geos in self.scan_geolocated_records:
                for g in geos:
                    label = g.detection.cls_name or str(g.detection.cls_id)
                    self.get_logger().info(
                        f"[SCAN] WP {wp_idx:02d}: {label} conf={g.detection.conf:.2f} "
                        f"lat={g.lat:.6f} lon={g.lon:.6f} dist={g.distance_m:.1f}m brg={g.bearing_deg:.1f}deg"
                    )
        except Exception as e:
            self.get_logger().warning(f"[SCAN] geolocation log failed: {e}")

    # --------------------------
    # Route follow (VSD-equivalent)
    # --------------------------

    def _set_mode_for_route(self) -> bool:
        try:
            if not self.set_mode_client.wait_for_service(timeout_sec=1.0):
                self.get_logger().warning("set_mode service not ready")
                return False

            for mode in ("GUIDED", "OFFBOARD"):
                req = SetMode.Request()
                req.custom_mode = mode
                fut = self.set_mode_client.call_async(req)

                start = time.time()
                while rclpy.ok() and fut.result() is None and (time.time() - start) < 2.0:
                    time.sleep(0.05)

                resp = fut.result()
                if resp and getattr(resp, "mode_sent", False):
                    self.get_logger().info(f"Flight mode set: {mode}")
                    return True

            self.get_logger().warning("Could not set GUIDED/OFFBOARD")
        except Exception as e:
            self.get_logger().warning(f"set_mode error: {e}")
        return False

    def _publish_setpoint(self, lat: float, lon: float, alt: float):
        stamp = self.get_clock().now().to_msg()

        # GeoPoseStamped
        geo = GeoPoseStamped()
        geo.header.stamp = stamp
        geo.pose.position.latitude = float(lat)
        geo.pose.position.longitude = float(lon)
        geo.pose.position.altitude = float(alt)
        self.route_pub.publish(geo)

        # GlobalPositionTarget
        raw = GlobalPositionTarget()
        raw.header.stamp = stamp
        raw.coordinate_frame = GlobalPositionTarget.FRAME_GLOBAL_REL_ALT
        raw.type_mask = (
            GlobalPositionTarget.IGNORE_VX
            | GlobalPositionTarget.IGNORE_VY
            | GlobalPositionTarget.IGNORE_VZ
            | GlobalPositionTarget.IGNORE_AFX
            | GlobalPositionTarget.IGNORE_AFY
            | GlobalPositionTarget.IGNORE_AFZ
            | GlobalPositionTarget.IGNORE_YAW
            | GlobalPositionTarget.IGNORE_YAW_RATE
        )
        raw.latitude = float(lat)
        raw.longitude = float(lon)
        raw.altitude = float(alt)
        self.route_raw_pub.publish(raw)

    def _publish_setpoint_with_yaw(self, lat: float, lon: float, alt: float, heading_deg: float):
        """Publish setpoint with heading control.

        Note: MAVROS setpoint_raw uses ENU yaw (0 = East, +90 = North).
        heading_deg is compass-style (0 = North, 90 = East).
        Conversion: yaw_rad = radians(90 - heading_deg).
        """
        stamp = self.get_clock().now().to_msg()

        # GeoPoseStamped (position only)
        geo = GeoPoseStamped()
        geo.header.stamp = stamp
        geo.pose.position.latitude = float(lat)
        geo.pose.position.longitude = float(lon)
        geo.pose.position.altitude = float(alt)
        self.route_pub.publish(geo)

        # GlobalPositionTarget with yaw
        raw = GlobalPositionTarget()
        raw.header.stamp = stamp
        raw.coordinate_frame = GlobalPositionTarget.FRAME_GLOBAL_REL_ALT
        raw.type_mask = (
            GlobalPositionTarget.IGNORE_VX
            | GlobalPositionTarget.IGNORE_VY
            | GlobalPositionTarget.IGNORE_VZ
            | GlobalPositionTarget.IGNORE_AFX
            | GlobalPositionTarget.IGNORE_AFY
            | GlobalPositionTarget.IGNORE_AFZ
            | GlobalPositionTarget.IGNORE_YAW_RATE
        )
        raw.latitude = float(lat)
        raw.longitude = float(lon)
        raw.altitude = float(alt)
        # Convert heading (N=0, E=90) -> ENU yaw (E=0, N=+90)
        yaw_rad = math.radians(90.0 - float(heading_deg))
        raw.yaw = yaw_rad
        self.route_raw_pub.publish(raw)

    def _has_reached(self, target_lat: float, target_lon: float, target_alt: float) -> Tuple[bool, float, bool]:
        """Check reach condition with distance/alt tolerance."""
        if not self.gnss_ready:
            return False, 0.0, False
        cur_lat, cur_lon = self.gnss_lat, self.gnss_lon
        dist, _ = gnss_distance(cur_lat, cur_lon, target_lat, target_lon)
        alt_ok = True
        if self.rel_alt is not None:
            alt_ok = abs(self.rel_alt - target_alt) <= self.route_reach_alt_thresh_m
        reached = (dist <= self.route_reach_thresh_m) and alt_ok
        return reached, dist, alt_ok

    def _circle_around_point(self, center_lat, center_lon, alt, circle_duration=20.0, radius_m=5.0):
        """Circle a point while facing its center and sample plate texts.

        Returns:
            Optional[str]: Plate text chosen via majority/strongest OCR hit during circle
        """
        rate = 1.0 / self.route_rate_hz
        circle_steps = int(circle_duration * self.route_rate_hz)

        self.get_logger().info(
            f"[CIRCLE] start center=({center_lat:.6f},{center_lon:.6f}) dur={circle_duration}s r={radius_m}m"
        )

        plate_candidates: List[Tuple[str, Optional[float]]] = []
        plate_hits = 0
        capture_every = max(1, int(self.route_rate_hz * 2))  # ~2 Hz sampling

        for step in range(circle_steps):
            if not self.follow_route or not rclpy.ok():
                self.get_logger().info("[CIRCLE] canceled")
                return None

            angle_deg = (step / max(circle_steps, 1)) * 360.0
            angle_rad = math.radians(angle_deg)

            east_offset_m = radius_m * math.sin(angle_rad)
            north_offset_m = radius_m * math.cos(angle_rad)

            circle_lat, circle_lon, _ = ned_to_gnss(
                center_lat, center_lon, alt,
                north_offset_m, east_offset_m, 0.0
            )
            _, brg_to_center = gnss_distance(circle_lat, circle_lon, center_lat, center_lon)
            self._publish_setpoint_with_yaw(circle_lat, circle_lon, alt, heading_deg=brg_to_center)

            # sample detections periodically
            if (step % capture_every) == 0 or step == circle_steps - 1:
                geos = self.geolocate_detections(
                    publish=False,
                    attach_plate_to_cars=True,
                    add_to_car_list=False,
                    min_conf=0.65,
                )
                if geos:
                    for g in geos:
                        if g.detection.text:
                            plate_candidates.append((g.detection.text, g.detection.text_conf))
                    plate_hits += sum(
                        1
                        for g in geos
                        if (g.detection.cls_name and "plate" in (g.detection.cls_name or "").lower()) or g.detection.text
                    )

            time.sleep(rate)

        self.get_logger().info("[CIRCLE] done")

        if plate_hits > 0:
            self.get_logger().info(f"[CIRCLE] plate captures: {plate_hits}")

        chosen_plate, reason = self._select_plate_candidate(plate_candidates)
        if chosen_plate:
            self.get_logger().info(f"[CIRCLE] selected plate '{chosen_plate}' via {reason}")
        else:
            reason_info = f" ({reason})" if reason else ""
            self.get_logger().info(f"[CIRCLE] no reliable plate text collected{reason_info}")

        return chosen_plate

    def look_plate(
        self,
        center_lat: float,
        center_lon: float,
        alt: float,
        target_heading_deg: float,
        front_distance_m: float = 4.0,
        back_distance_m: float = 4.0,
        hold_duration_s: float = 7.0,
    ):
        """Move to front/back of the car using heading, keeping yaw pointed to the car."""
        rate = 1.0 / self.route_rate_hz
        try:
            heading = float(target_heading_deg) % 360.0
        except Exception:
            self.get_logger().info("[LOOK_PLATE] invalid heading -> skip")
            return

        def _offset_lat_lon(distance_m: float) -> Tuple[float, float]:
            heading_rad = math.radians(heading)
            north = distance_m * math.cos(heading_rad)
            east = distance_m * math.sin(heading_rad)
            lat, lon, _ = ned_to_gnss(center_lat, center_lon, alt, north, east, 0.0)
            return lat, lon

        front_lat, front_lon = _offset_lat_lon(front_distance_m)
        back_lat, back_lon = _offset_lat_lon(-back_distance_m)

        visits = [
            (front_lat, front_lon, "front"),
            (back_lat, back_lon, "back"),
        ]

        plate_candidates: List[Tuple[str, Optional[float]]] = []

        for target_lat, target_lon, label in visits:
            brg_to_car = gnss_distance(target_lat, target_lon, center_lat, center_lon)[1]
            self.get_logger().info(
                f"[LOOK_PLATE] -> {label} lat={target_lat:.6f} lon={target_lon:.6f} face={brg_to_car:.1f}deg"
            )
            start_t = time.time()
            reached_count = 0
            reached_confirmed = False
            timeout_s = max(180.0, self.route_timeout_s * 5.0)
            while self.follow_route and rclpy.ok():
                self._publish_setpoint_with_yaw(target_lat, target_lon, alt, heading_deg=brg_to_car)

                reached, dist, alt_ok = self._has_reached(target_lat, target_lon, alt)
                if reached:
                    reached_count += 1
                    if reached_count >= self.reach_confirm_steps:
                        reached_confirmed = True
                        break
                else:
                    reached_count = 0

                if (time.time() - start_t) > timeout_s:
                    self.get_logger().warning(f"[LOOK_PLATE] {label} timeout ({timeout_s:.0f}s) -> continue")
                    break

                time.sleep(rate)

            if not reached_confirmed:
                self.get_logger().warning(f"[LOOK_PLATE] {label} not reached -> skip hold")
                continue

            # hold while looking at the car
            hold_until = time.time() + hold_duration_s
            capture_every = max(1, int(self.route_rate_hz * 2))  # capture ~2hz
            step = 0
            plate_hits = 0
            while self.follow_route and rclpy.ok() and time.time() < hold_until:
                if not self.follow_route or not rclpy.ok():
                    return
                self._publish_setpoint_with_yaw(target_lat, target_lon, alt, heading_deg=brg_to_car)
                if step % capture_every == 0 or time.time() >= hold_until:
                    geos = self.geolocate_detections(
                        publish=False,
                        attach_plate_to_cars=True,
                        add_to_car_list=False,
                        min_conf=0.65,
                    )
                    if geos:
                        for g in geos:
                            if g.detection.text:
                                plate_candidates.append((g.detection.text, g.detection.text_conf))
                        plate_hits += sum(
                            1
                            for g in geos
                            if (g.detection.cls_name and "plate" in g.detection.cls_name.lower()) or g.detection.text
                        )
                step += 1
                time.sleep(rate)
        if plate_hits > 0:
            self.get_logger().info(f"[LOOK_PLATE] plate captures during front/back: {plate_hits}")

        chosen_plate, reason = self._select_plate_candidate(plate_candidates)
        if chosen_plate:
            self.get_logger().info(f"[LOOK_PLATE] selected plate '{chosen_plate}' via {reason}")
        else:
            reason_info = f" ({reason})" if reason else ""
            self.get_logger().info(f"[LOOK_PLATE] no reliable plate text collected for this car{reason_info}")

        # finalize scanned car with plate if available
        self._mark_car_scanned(center_lat, center_lon, plate=chosen_plate, plate_conf=None)

    def _start_route_follow(
        self,
        waypoints: List[Tuple[float, float]],
        waypoint_alts: List[float],
        waypoint_headings: Optional[List[Optional[float]]] = None,
        source: str = "route_follow",
        force_yolo_on: bool = False,
    ):
        """
        VSD worker:
          - publish at ROUTE_RATE_HZ
          - reach check <= ROUTE_REACH_THRESH_M
          - timeout ROUTE_TIMEOUT_S
          - if reached and heading info exists: visit front/back points via look_plate
          - loiter ROUTE_LOITER_S by continuing to publish same wp
        """
        if self.route_thread and self.route_thread.is_alive():
            self.get_logger().warning("Route already active; not starting new one")
            return

        self.follow_route = True
        self.active_route_source = source

        waypoints_with_alt = [
            (
                lat,
                lon,
                waypoint_alts[i] if i < len(waypoint_alts) else waypoint_alts[-1]
            )
            for i, (lat, lon) in enumerate(waypoints)
        ]
        # Track visited waypoints
        visited_set = set()
        self._publish_route_state(waypoints_with_alt, current_index=0, active=True, source=source, visited_indices=visited_set)
        # face forward while traveling to cars
        self._set_gimbal_pitch(0.0)

        def _worker():
            nonlocal visited_set
            rate = 1.0 / self.route_rate_hz
            prev_yolo_state = self.yolo_enabled_state
            prev_ocr_state = self.ocr_enabled_state
            try:
                if source in ("travel_cars", "scan_followup"):
                    self.suppress_geolocated_publish = True
                if force_yolo_on:
                    self._set_yolo(True)
                    self._set_ocr(True)
                self._set_mode_for_route()

                for i, (lat, lon) in enumerate(waypoints):
                    alt = waypoint_alts[i] if i < len(waypoint_alts) else waypoint_alts[-1]
                    wp_heading = waypoint_headings[i] if waypoint_headings and i < len(waypoint_headings) else None
                    hop_dist = 0.0
                    transit_alt = alt
                    if self.enable_transit_hop and i > 0:
                        prev_lat, prev_lon = waypoints[i - 1]
                        hop_dist, _ = gnss_distance(prev_lat, prev_lon, lat, lon)
                        if hop_dist > 20.0:
                            transit_alt = alt + 10.0
                    self._publish_route_state(waypoints_with_alt, current_index=i, active=True, source=source, visited_indices=visited_set)
                    self.get_logger().info(
                        f"[ROUTE] WP {i+1}/{len(waypoints)} lat={lat:.6f} lon={lon:.6f} alt={alt:.1f} "
                        f"hop={hop_dist:.1f}m transit_alt={transit_alt:.1f} heading={wp_heading}"
                    )

                    start_t = time.time()
                    reached = False
                    reached_count = 0
                    wp_timeout_s = self.route_timeout_s
                    if source in ("travel_cars", "scan_followup"):
                        wp_timeout_s = max(self.route_timeout_s * 5.0, 300.0)

                    while self.follow_route and rclpy.ok():
                        self._publish_setpoint(lat, lon, transit_alt)

                        reached_now, dist, alt_ok = self._has_reached(lat, lon, transit_alt)
                        if reached_now:
                            reached_count += 1
                            if reached_count >= self.reach_confirm_steps:
                                self.get_logger().info(
                                    f"[ROUTE] WP {i+1} reached (d={dist:.1f}m, alt_ok={alt_ok}, confirmed={reached_count})"
                                )
                            reached = True
                            break
                        else:
                            reached_count = 0

                        if (time.time() - start_t) > wp_timeout_s:
                            self.get_logger().warning(f"[ROUTE] WP {i+1} timeout ({wp_timeout_s}s) -> next")
                            break

                        time.sleep(rate)

                    # descend to target alt if we transited high (only if transit hop enabled)
                    if self.enable_transit_hop and reached and transit_alt > alt:
                        steps = 10
                        for s in range(steps):
                            if not self.follow_route or not rclpy.ok():
                                break
                            interp_alt = transit_alt - (transit_alt - alt) * (s + 1) / steps
                            self._publish_setpoint(lat, lon, interp_alt)
                            time.sleep(rate)

                    if not self.follow_route or not rclpy.ok():
                        self.get_logger().info("[ROUTE] canceled")
                        return

                    # Mark this waypoint as visited
                    visited_set.add(i)

                    # heading-aware look_plate; fallback to circle if heading missing
                    if reached and (i < len(waypoints) - 1):
                        if wp_heading is not None:
                            self.look_plate(lat, lon, alt, wp_heading)
                        else:
                            self.get_logger().info(f"[ROUTE] WP {i+1}: no heading -> circle fallback")
                            plate = self._circle_around_point(lat, lon, alt, circle_duration=30.0, radius_m=4.0)
                            self._mark_car_scanned(lat, lon, plate=plate, plate_conf=None)
                        
                        # Update route state with visited info
                        self._publish_route_state(waypoints_with_alt, current_index=i+1, active=True, source=source, visited_indices=visited_set)

                    # loiter publish
                    loiter_steps = int(self.route_loiter_s * self.route_rate_hz)
                    for _ in range(max(1, loiter_steps)):
                        if not self.follow_route or not rclpy.ok():
                            return
                        self._publish_setpoint(lat, lon, alt)
                        time.sleep(rate)

                # Mark last waypoint as visited
                visited_set.add(len(waypoints) - 1)
                self.get_logger().info("[ROUTE] finished")

            except Exception as e:
                self.get_logger().error(f"[ROUTE] error: {e}")
            finally:
                if force_yolo_on and prev_yolo_state is False:
                    self._set_yolo(False)
                if force_yolo_on and prev_ocr_state is False:
                    self._set_ocr(False)
                if source in ("travel_cars", "scan_followup"):
                    self.suppress_geolocated_publish = False
                self.follow_route = False
                try:
                    last_idx = max(len(waypoints_with_alt) - 1, 0)
                    self._publish_route_state(
                        waypoints_with_alt,
                        current_index=last_idx,
                        active=False,
                        source=source,
                        visited_indices=visited_set,
                    )
                except Exception:
                    pass
                self._publish_route_state([], current_index=0, active=False, source=source)
                self.active_route_source = None

        self.route_thread = threading.Thread(target=_worker, daemon=True)
        self.route_thread.start()

    # --------------------------
    # Scan route (A* over tiles): yaw=0 while moving, hold 10s with YOLO ON
    # --------------------------

    def _set_yolo(self, enable: bool):
        try:
            if not self.yolo_client.wait_for_service(timeout_sec=1.0):
                self.get_logger().warning("YOLO service not available")
                return False
            req = SetBool.Request()
            req.data = bool(enable)
            fut = self.yolo_client.call_async(req)
            start = time.time()
            while rclpy.ok() and fut.result() is None and (time.time() - start) < 2.0:
                time.sleep(0.05)
            resp = fut.result()
            ok = bool(resp.success) if resp is not None else False
            if ok:
                self.yolo_enabled_state = bool(enable)
            self.get_logger().info(f"YOLO -> {'ON' if enable else 'OFF'} (ok={ok})")
            return ok
        except Exception as e:
            self.get_logger().warning(f"YOLO toggle failed: {e}")
            return False

    def _set_yaw_estimation(self, enable: bool):
        try:
            if not self.yaw_est_client.wait_for_service(timeout_sec=1.0):
                self.get_logger().warning("Yaw estimation service not available")
                return False
            req = SetBool.Request()
            req.data = bool(enable)
            fut = self.yaw_est_client.call_async(req)
            start = time.time()
            while rclpy.ok() and fut.result() is None and (time.time() - start) < 2.0:
                time.sleep(0.05)
            resp = fut.result()
            ok = bool(resp.success) if resp is not None else False
            if ok:
                self.yaw_est_enabled_state = bool(enable)
            self.get_logger().info(f"Yaw estimation -> {'ON' if enable else 'OFF'} (ok={ok})")
            return ok
        except Exception as e:
            self.get_logger().warning(f"Yaw estimation toggle failed: {e}")
            return False

    def _set_ocr(self, enable: bool):
        try:
            if not self.ocr_client.wait_for_service(timeout_sec=1.0):
                self.get_logger().warning("OCR service not available")
                return False
            req = SetBool.Request()
            req.data = bool(enable)
            fut = self.ocr_client.call_async(req)
            start = time.time()
            while rclpy.ok() and fut.result() is None and (time.time() - start) < 2.0:
                time.sleep(0.05)
            resp = fut.result()
            ok = bool(resp.success) if resp is not None else False
            if ok:
                self.ocr_enabled_state = bool(enable)
            self.get_logger().info(f"OCR -> {'ON' if enable else 'OFF'} (ok={ok})")
            return ok
        except Exception as e:
            self.get_logger().warning(f"OCR toggle failed: {e}")
            return False

    def _start_scan_route_follow(self, waypoints: List[Tuple[float, float]], alt_agl: float):
        if self.route_thread and self.route_thread.is_alive():
            self.get_logger().warning("Route already active; not starting scan route")
            return

        self.follow_route = True
        self.active_route_source = "scan_route"
        self.scan_geolocated_records = []
        self.scan_all_geolocated = []
        self.scan_in_progress = True
        self._clear_scan_candidates()
        self.scanned_cars = []
        self.car_detections = []
        self.scan_origin = (self.gnss_lat, self.gnss_lon)
        self.scan_origin_alt = float(self.rel_alt) if self.rel_alt is not None else None
        waypoints_with_alt = [(lat, lon, alt_agl) for lat, lon in waypoints]
        # Track visited waypoints
        visited_set = set()
        self._publish_route_state(waypoints_with_alt, current_index=0, active=True, source="scan_route", visited_indices=visited_set)
        # notify listeners to clear detection previews for this scan
        self._publish_geolocated([], reset=True)
        self._publish_car_detections(reset=True)
        # during scan transits look forward
        self._set_gimbal_pitch(0.0)

        def _worker():
            nonlocal visited_set
            rate = 1.0 / self.route_rate_hz
            started_followup = False
            try:
                self._set_mode_for_route()
                # Ensure YOLO is OFF during transits
                self._set_yolo(False)
                # Enable yaw estimation for scan
                self._set_yaw_estimation(True)

                for i, (lat, lon) in enumerate(waypoints):
                    self._publish_route_state(waypoints_with_alt, current_index=i, active=True, source="scan_route", visited_indices=visited_set)
                    self.get_logger().info(f"[SCAN] WP {i+1}/{len(waypoints)} lat={lat:.6f} lon={lon:.6f} alt={alt_agl:.1f}")

                    # Transit with yaw=0 (north)
                    start_t = time.time()
                    reached = False
                    while self.follow_route and rclpy.ok():
                        self._publish_setpoint_with_yaw(lat, lon, alt_agl, heading_deg=0.0)
                        if self.gnss_ready:
                            cur_lat, cur_lon = self.gnss_lat, self.gnss_lon
                            dist, _ = gnss_distance(cur_lat, cur_lon, lat, lon)
                            alt_ok = True
                            if self.rel_alt is not None:
                                alt_ok = abs(self.rel_alt - alt_agl) <= self.route_reach_alt_thresh_m
                            if dist <= self.route_reach_thresh_m and alt_ok:
                                reached = True
                                break
                        if (time.time() - start_t) > self.route_timeout_s:
                            self.get_logger().warning(f"[SCAN] WP {i+1} timeout -> continue")
                            break
                        time.sleep(rate)

                    if not self.follow_route or not rclpy.ok():
                        self.get_logger().info("[SCAN] canceled")
                        self._publish_geolocated([], reset=True)
                        return

                    # Mark waypoint as visited
                    visited_set.add(i)
                    self._publish_route_state(waypoints_with_alt, current_index=i, active=True, source="scan_route", visited_indices=visited_set)

                    # Hold 10s at point with YOLO ON
                    self._set_gimbal_pitch(-90.0)
                    self._set_yolo(True)
                    self._set_ocr(True)
                    hold_steps = int(10.0 * self.route_rate_hz)
                    total_steps = max(1, hold_steps)

                    for _ in range(total_steps):
                        if not self.follow_route or not rclpy.ok():
                            self._set_yolo(False)
                            self._set_ocr(False)
                            return
                        self._publish_setpoint_with_yaw(lat, lon, alt_agl, heading_deg=0.0)
                        time.sleep(rate)
                    # After full wait, take geolocation once
                    geos = self.geolocate_detections(
                        publish=False,
                        filter_to_cars=True,
                        add_to_car_list=False,
                        min_conf=0.65,
                    )
                    if geos:
                        self.scan_all_geolocated.extend(geos)
                        self.scan_geolocated_records.append((i + 1, geos))
                        self._add_scan_candidates(geos)
                        self.get_logger().info(f"[SCAN] WP {i+1}: geolocated {len(geos)} car detections")
                    self._set_yolo(False)
                    self._set_ocr(False)
                    self._set_gimbal_pitch(0.0)

                self._log_scan_geolocations()
                try:
                    all_geos: List[GeolocatedDetection] = []
                    for _, geos in self.scan_geolocated_records:
                        all_geos.extend(geos)

                    filtered_area = [g for g in all_geos if self._is_inside_scan_area(g.lat, g.lon)]
                    cars = self._filter_car_geos(filtered_area)
                    if cars:
                        self._add_scan_candidates(cars)
                        self._set_cars_to_go(self.scan_car_candidates, reset=True)

                    if not cars:
                        self.get_logger().info("[SCAN] No car detections inside mission area; skipping follow-up route.")
                    else:
                        start_point = (self.gnss_lat, self.gnss_lon)
                        home_point = self.scan_origin or start_point
                        ordered_geos = self._order_geos_by_astar(start_point, self.scan_car_candidates, end=home_point)
                        if not ordered_geos:
                            self.get_logger().warning("[SCAN] A* tour failed for detected cars")
                        else:
                            # Start from current pose (implicit), visit all cars, RETURN to home point at end
                            waypoints_geo = [(g.lat, g.lon) for g in ordered_geos] + [home_point]

                            origin_alt = self.scan_origin_alt if self.scan_origin_alt is not None else self.rel_alt
                            if origin_alt is None or origin_alt < 0.1:
                                origin_alt = float(self.route_visit_alt)
                            waypoint_alts = [float(self.route_visit_alt)] * len(ordered_geos) + [origin_alt]
                            waypoint_headings = [g.target_heading_deg for g in ordered_geos] + [None]

                            # allow new route thread to start
                            self._publish_route_state([], current_index=0, active=False, source="scan_route")
                            self.active_route_source = None
                            self._publish_geolocated([], reset=True)
                            self.route_thread = None
                            self._start_route_follow(
                                waypoints_geo,
                                waypoint_alts,
                                waypoint_headings=waypoint_headings,
                                source="scan_followup",
                                force_yolo_on=True,
                            )
                            started_followup = True
                except Exception as e:
                    self.get_logger().warning(f"[SCAN] follow-up car route failed: {e}")

                self.get_logger().info("[SCAN] route finished")
            except Exception as e:
                self.get_logger().error(f"[SCAN] error: {e}")
            finally:
                self._set_yaw_estimation(False)
                self.scan_in_progress = False
                if not started_followup:
                    self.follow_route = False
                    self._publish_route_state([], current_index=0, active=False, source="scan_route")
                    self.active_route_source = None
                    self._publish_geolocated([], reset=True)

        self.route_thread = threading.Thread(target=_worker, daemon=True)
        self.route_thread.start()

    def _handle_travel_scan(self, request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
        if not request.data:
            self.follow_route = False
            self._publish_route_state([], current_index=0, active=False, source="scan_route")
            self.active_route_source = None
            response.success = True
            response.message = "Scan route canceled"
            return response

        if not self.gnss_ready:
            response.success = False
            response.message = "GNSS not ready"
            return response

        if not self.scan_tiles:
            response.success = False
            response.message = "No scan tiles available"
            return response

        origin = (self.gnss_lat, self.gnss_lon)
        targets = list(self.scan_tiles)

        # A* order
        ordered, _astar_len = astar_tour(origin, targets)
        if not ordered:
            response.success = False
            response.message = "A* tour failed for scan tiles"
            return response

        # Start scan route
        self._start_scan_route_follow(ordered, alt_agl=float(self.scan_alt_agl))
        response.success = True
        response.message = f"Scan route started: {len(ordered)} tiles"
        return response

    # --------------------------
    # Service: travel cars (VSD-style A* tour)
    # --------------------------

    def _filter_car_geos(self, geos: List[GeolocatedDetection]) -> List[GeolocatedDetection]:
        cars = []
        for g in geos:
            name = (g.detection.cls_name or "").lower()
            cls_id = g.detection.cls_id
            if "car" in name or cls_id == 2:
                cars.append(g)
        cars.sort(key=lambda x: x.detection.conf, reverse=True)
        return cars

    def _order_geos_by_astar(self, origin: Tuple[float, float], geos: List[GeolocatedDetection], end: Optional[Tuple[float, float]] = None) -> List[GeolocatedDetection]:
        """Order geolocated detections using existing A* helper while preserving metadata."""
        if not geos:
            return []
        # Respect scan area bounds if present
        if self.scan_area_bounds:
            geos = [g for g in geos if self._is_inside_scan_area(g.lat, g.lon)]
            if not geos:
                return []
        coords = [(g.lat, g.lon) for g in geos]
        ordered_coords, _ = astar_tour(origin, coords, end=end)
        if not ordered_coords:
            return []

        remaining = list(geos)
        ordered_geos: List[GeolocatedDetection] = []
        for lat, lon in ordered_coords:
            best_idx = None
            best_dist = 1e9
            for idx, g in enumerate(remaining):
                dist, _ = gnss_distance(lat, lon, g.lat, g.lon)
                if dist < best_dist:
                    best_dist = dist
                    best_idx = idx
            if best_idx is None:
                continue
            ordered_geos.append(remaining.pop(best_idx))
        return ordered_geos

    def _handle_travel_cars(self, request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
        if not request.data:
            self.follow_route = False
            self._publish_route_state([], current_index=0, active=False, source=self.active_route_source or "travel_cars")
            self.active_route_source = None
            response.success = True
            response.message = "Route canceled"
            return response

        cars = list(self.car_detections)
        if not cars:
            geos = self.geolocate_detections(filter_to_cars=True, min_conf=0.65)
            cars = self._filter_car_geos(geos)
        
        # Filter cars to only those inside scan area
        if self.scan_area_bounds:
            cars_inside = [c for c in cars if self._is_inside_scan_area(c.lat, c.lon)]
            filtered_count = len(cars) - len(cars_inside)
            if filtered_count > 0:
                self.get_logger().info(f"[TRAVEL_CARS] Filtered {filtered_count} cars outside scan area")
            cars = cars_inside
        
        if not cars:
            response.success = False
            response.message = "No car targets inside scan area (or telemetry not ready)"
            return response

        origin = (self.gnss_lat, self.gnss_lon)

        ordered_geos = self._order_geos_by_astar(origin, cars, end=origin)

        if not ordered_geos:
            response.success = False
            response.message = "A* tour failed"
            return response

        # waypoints_geo = start(origin) + ordered_geos + return(origin)
        waypoints_geo = [origin] + [(g.lat, g.lon) for g in ordered_geos] + [origin]

        # VSD: origin_alt = drone_alt (rel_alt), targets alt = ROUTE_VISIT_ALT_M, return origin_alt
        if self.rel_alt is None or self.rel_alt < 0.1:
            response.success = False
            response.message = "Relative altitude not ready"
            return response

        origin_alt = float(self.rel_alt)
        waypoint_alts = [origin_alt] + [float(self.route_visit_alt)] * len(ordered_geos) + [origin_alt]
        waypoint_headings = [None] + [g.target_heading_deg for g in ordered_geos] + [None]

        waypoints_geo = [origin] + [(g.lat, g.lon) for g in ordered_geos] + [origin]

        # reset scanned list and publish pending cars
        self.scanned_cars = []
        self._set_cars_to_go(ordered_geos, reset=True)

        self._start_route_follow(
            waypoints_geo,
            waypoint_alts,
            waypoint_headings=waypoint_headings,
            source="travel_cars",
            force_yolo_on=True,
        )

        response.success = True
        response.message = f"Route started: {len(ordered_geos)} targets (heading-aware)"
        return response

    def _handle_cancel_mission(self, request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
        """Stop current mission/route and return to home."""
        if not request.data:
            response.success = False
            response.message = "İptal komutu bekleniyor (data=true)."
            return response

        self.follow_route = False
        self._publish_route_state([], current_index=0, active=False, source="cancel")

        if self.home_lla is None:
            response.success = False
            response.message = "Home konumu yok (GNSS hazır değil)."
            return response

        home_lat, home_lon, home_alt = self.home_lla
        target_alt = float(self.rel_alt) if self.rel_alt is not None and self.rel_alt > 0.1 else float(self.route_visit_alt)

        def _return_home():
            try:
                for _ in range(30):
                    if not rclpy.ok():
                        break
                    self._publish_setpoint(home_lat, home_lon, target_alt)
                    time.sleep(0.2)
                self.get_logger().info("Görev iptal -> Home setpoint gönderildi")
            except Exception as e:
                self.get_logger().warning(f"Home dönüş hatası: {e}")

        threading.Thread(target=_return_home, daemon=True).start()
        response.success = True
        response.message = "Görev iptal edildi, home setpoint gönderildi"
        return response


def main(args=None):
    rclpy.init(args=args)
    node = UAVControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.follow_route = False
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
