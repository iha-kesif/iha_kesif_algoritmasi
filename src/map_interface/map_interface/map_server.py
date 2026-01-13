#!/usr/bin/env python3
"""
map_server.py (clean)

ROS2 (MAVROS) + aiohttp Web UI bridge:
- Drone position/state/velocity/rel_alt -> WebSocket broadcast (10 Hz)
- uav/detections (String JSON) -> WebSocket broadcast
- Mission area polygon -> publish to 'mission/area' (PolygonStamped)
- Commands via WebSocket:
  takeoff, start_mission, goto, rtl, land, guided, speed_high,
  change_alt, yaw, camera, gimbal (delta), gimbal_set (absolute), gimbal_center

Notes:
- MAVROS sensor topics use BEST_EFFORT QoS.
- Web server runs on an asyncio loop, ROS spins in a background thread.
"""

from __future__ import annotations

import asyncio
import json
import math
import threading
import time
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Set, Tuple

from aiohttp import web
import importlib.resources as pkg_resources

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from rclpy.executors import ExternalShutdownException

from std_msgs.msg import String, Bool, Float64
from sensor_msgs.msg import NavSatFix
from geometry_msgs.msg import PolygonStamped, Point32
from geographic_msgs.msg import GeoPoseStamped
from geometry_msgs.msg import TwistStamped

from mavros_msgs.msg import State, GlobalPositionTarget, ParamValue, OverrideRCIn
from mavros_msgs.srv import CommandBool, SetMode, CommandTOL, ParamSet, CommandLong
from std_srvs.srv import SetBool
from common_utils import calculate_fov_footprint_lla, generate_scan_tiles_lla, gnss_distance, ned_to_gnss, gnss_to_ned


# --------------------------
# Small data containers
# --------------------------

@dataclass
class DronePosition:
    lat: float = 0.0
    lon: float = 0.0
    alt: float = 0.0


@dataclass
class DroneState:
    armed: bool = False
    mode: str = "UNKNOWN"
    connected: bool = False


@dataclass
class DroneVelocity:
    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    ground_speed: float = 0.0


@dataclass
class GimbalAnglesRad:
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0


# --------------------------
# ROS <-> Web bridge node
# --------------------------

class MapServerNode(Node):
    def __init__(self, loop: asyncio.AbstractEventLoop):
        super().__init__("map_server")
        self.loop = loop
        self.ws_clients: Set[web.WebSocketResponse] = set()

        # Current state
        self.pos = DronePosition()
        self.state = DroneState()
        self.vel = DroneVelocity()
        self.rel_alt: float = 0.0

        self.mission_area: List[List[float]] = []  # [[lat, lon], ...]
        self.target_plate: Optional[str] = None  # Target plate to search for
        # Route planning / following
        self.route_waypoints: List[Tuple[float, float, float]] = []  # (lat, lon, alt)
        self.route_index: int = 0
        self.route_active: bool = False
        self.route_last_switch: float = 0.0
        self.route_loiter_s: float = 3.0
        self.route_reach_thresh_m: float = 6.0
        self.latest_geolocated: Optional[Dict[str, Any]] = None
        self.latest_route_state: Optional[Dict[str, Any]] = None
        self.latest_car_detections: Optional[Dict[str, Any]] = None
        self.create_timer(0.5, self._route_tick)

        # Gimbal (rad)
        self.gimbal = GimbalAnglesRad()
        self.gimbal_limits = {
            "roll": (-0.523, 0.523),      # ~±30 deg
            "pitch": (-2.356, 0.785),     # -135 to +45 deg
            "yaw": (-2.7925, 2.7925),     # ~±160 deg
        }
        self.heading_deg: float = 0.0
        # Camera FOV defaults (Gazebo model close to RealSense D435)
        self.camera_fov_h_deg = 114.59
        self.camera_fov_v_deg = 99.23

        # QoS for MAVROS sensor streams
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            durability=DurabilityPolicy.VOLATILE,
        )

        # --- Subscriptions ---
        self.create_subscription(String, "uav/detections", self._detections_cb, 10)
        self.create_subscription(String, "uav_control/geolocated_detections", self._uav_geolocated_cb, 10)
        self.create_subscription(String, "uav_control/route_state", self._route_state_cb, 10)
        self.create_subscription(String, "uav_control/car_detections", self._car_state_cb, 10)
        self.create_subscription(String, "uav_control/gimbal_cmd", self._gimbal_cmd_cb, 10)
        self.create_subscription(String, "uav_control/target_plate_found", self._target_plate_found_cb, 10)
        self.create_subscription(NavSatFix, "/mavros/global_position/global", self._pos_cb, sensor_qos)
        self.create_subscription(State, "/mavros/state", self._state_cb, sensor_qos)
        self.create_subscription(TwistStamped, "/mavros/local_position/velocity_local", self._vel_cb, sensor_qos)
        self.create_subscription(Float64, "/mavros/global_position/rel_alt", self._rel_alt_cb, sensor_qos)
        self.create_subscription(Float64, "/mavros/global_position/compass_hdg", self._heading_cb, sensor_qos)

        # --- Publishers ---
        self.mission_area_pub = self.create_publisher(PolygonStamped, "mission/area", 10)
        self.target_plate_pub = self.create_publisher(String, "uav_control/target_plate", 10)
        self.camera_control_pub = self.create_publisher(Bool, "camera/control", 10)

        # For waypoint navigation (fallbacks)
        self.setpoint_global_pub = self.create_publisher(GeoPoseStamped, "/mavros/setpoint_position/global", 10)
        self.setpoint_raw_global_pub = self.create_publisher(GlobalPositionTarget, "/mavros/setpoint_raw/global", 10)

        # Gimbal control (Gazebo joints)
        self.gimbal_pitch_pub = self.create_publisher(Float64, "/gimbal/cmd_pitch", 10)
        self.gimbal_yaw_pub = self.create_publisher(Float64, "/gimbal/cmd_yaw", 10)
        self.gimbal_roll_pub = self.create_publisher(Float64, "/gimbal/cmd_roll", 10)

        # RC override for ArduPilot mount control
        self.rc_override_pub = self.create_publisher(OverrideRCIn, "/mavros/rc/override", 10)

        # --- Service clients ---
        self.arming_client = self.create_client(CommandBool, "/mavros/cmd/arming")
        self.set_mode_client = self.create_client(SetMode, "/mavros/set_mode")
        self.takeoff_client = self.create_client(CommandTOL, "/mavros/cmd/takeoff")
        self.param_set_client = self.create_client(ParamSet, "/mavros/param/set")
        self.command_long_client = self.create_client(CommandLong, "/mavros/cmd/command")
        self.yolo_client = self.create_client(SetBool, "video_stream_detector/enable_yolo")
        self.ocr_client = self.create_client(SetBool, "video_stream_detector/enable_ocr")
        self.yaw_est_client = self.create_client(SetBool, "video_stream_detector/enable_yaw_estimation")
        self.travel_cars_client = self.create_client(SetBool, "uav_control/travel_cars")
        self.cancel_mission_client = self.create_client(SetBool, "uav_control/cancel_mission")
        self.record_client = self.create_client(SetBool, "video_stream_detector/record")

        self._cmd_long_lock = asyncio.Lock()

        # Periodic UI push
        self.create_timer(0.1, self._tick_send_position_update)  # 10 Hz

        # initial gimbal state
        self.reset_gimbal()

        self.get_logger().info("Map server node initialized")
        self.get_logger().info("Web interface: http://localhost:8080/")

    # --------------------------
    # ROS callbacks
    # --------------------------

    def _pos_cb(self, msg: NavSatFix):
        self.pos.lat = msg.latitude
        self.pos.lon = msg.longitude
        self.pos.alt = msg.altitude

    def _state_cb(self, msg: State):
        self.state.armed = bool(msg.armed)
        self.state.mode = msg.mode or "UNKNOWN"
        self.state.connected = bool(msg.connected)

    def _vel_cb(self, msg: TwistStamped):
        vx = float(msg.twist.linear.x)
        vy = float(msg.twist.linear.y)
        vz = float(msg.twist.linear.z)
        self.vel.vx = vx
        self.vel.vy = vy
        self.vel.vz = vz
        self.vel.ground_speed = math.sqrt(vx * vx + vy * vy)

    def _rel_alt_cb(self, msg: Float64):
        self.rel_alt = float(msg.data)

    def _heading_cb(self, msg: Float64):
        try:
            self.heading_deg = float(msg.data)
        except Exception:
            # Keep last known heading if parsing fails
            pass

    def _detections_cb(self, msg: String):
        # msg.data is expected to be JSON string (already prepared by detector side)
        self._publish_ws_raw(msg.data)

    def _uav_geolocated_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                return
            data.setdefault("type", "geolocated_detections")
            self.latest_geolocated = data
            self._publish_ws(data)
        except Exception as e:
            self.get_logger().warning(f"Geolocated detection parse failed: {e}")

    def _route_state_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                return
            data.setdefault("type", "uav_route_state")
            self.latest_route_state = data
            self._publish_ws(data)
        except Exception as e:
            self.get_logger().warning(f"Route state parse failed: {e}")

    def _car_state_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                return
            data.setdefault("type", "car_detections")
            self.latest_car_detections = data
            self._publish_ws(data)
        except Exception as e:
            self.get_logger().warning(f"Car state parse failed: {e}")

    def _target_plate_found_cb(self, msg: String):
        """Handle target plate found event from uav_control."""
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                return
            data.setdefault("type", "target_plate_found")
            self._publish_ws(data)
            self.get_logger().info(f"Target plate found: {data.get('plate')} at ({data.get('lat')}, {data.get('lon')})")
        except Exception as e:
            self.get_logger().warning(f"Target plate found parse failed: {e}")

    def _gimbal_cmd_cb(self, msg: String):
        """Handle gimbal commands coming from uav_control (json: {type: 'gimbal_set', pitch/yaw/roll})."""
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                return
            cmd_type = data.get("type")
            if cmd_type == "gimbal_set":
                pitch = data.get("pitch")
                yaw = data.get("yaw")
                roll = data.get("roll")
                pitch = float(pitch) if pitch is not None else None
                yaw = float(yaw) if yaw is not None else None
                roll = float(roll) if roll is not None else None
                self.set_gimbal_absolute(pitch, yaw, roll)
        except Exception as e:
            self.get_logger().warning(f"Gimbal cmd parse failed: {e}")

    # --------------------------
    # WebSocket broadcasting
    # --------------------------

    def _publish_ws_raw(self, data_str: str):
        # thread-safe scheduling onto aiohttp loop
        def _schedule():
            asyncio.create_task(self._broadcast_str(data_str))
        try:
            self.loop.call_soon_threadsafe(_schedule)
        except Exception as e:
            self.get_logger().debug(f"WS schedule failed: {e}")

    def _publish_ws(self, payload: Dict[str, Any]):
        self._publish_ws_raw(json.dumps(payload))

    async def _broadcast_str(self, data_str: str):
        dead: List[web.WebSocketResponse] = []
        for ws in list(self.ws_clients):
            try:
                await ws.send_str(data_str)
            except Exception:
                dead.append(ws)
        for ws in dead:
            try:
                self.ws_clients.remove(ws)
            except KeyError:
                pass

    # --------------------------
    # Periodic UI tick
    # --------------------------

    def _tick_send_position_update(self):
        if (self.pos.lat == 0.0 and self.pos.lon == 0.0):
            return

        payload = self._build_drone_payload()
        self._publish_ws(payload)

    # --------------------------
    # Helpers
    # --------------------------

    def _calculate_camera_fov(self) -> Optional[Dict[str, Any]]:
        # Require valid GNSS and positive relative altitude
        if (self.pos.lat == 0.0 and self.pos.lon == 0.0):
            return None
        altitude_agl = float(self.rel_alt) if self.rel_alt is not None else 0.0
        if altitude_agl <= 0.0:
            return None

        try:
            area_m2, corners = calculate_fov_footprint_lla(
                home_lat=self.pos.lat,
                home_lon=self.pos.lon,
                home_alt=self.pos.alt,
                fov_h_deg=self.camera_fov_h_deg,
                fov_v_deg=self.camera_fov_v_deg,
                altitude=altitude_agl,
                cam_pitch_deg=math.degrees(self.gimbal.pitch) + 90,
                cam_yaw_deg=math.degrees(self.gimbal.yaw),
                heading_deg=self.heading_deg,
            )
        except Exception as e:
            self.get_logger().debug(f"FOV hesaplanamadı: {e}")
            return None

        corners_lla = [[float(lat), float(lon)] for lat, lon in corners]
        return {"area_m2": float(area_m2), "corners": corners_lla}

    def _build_drone_payload(self) -> Dict[str, Any]:
        payload: Dict[str, Any] = {
            "type": "drone_position",
            "lat": self.pos.lat,
            "lon": self.pos.lon,
            "alt": self.pos.alt,
            "rel_alt": self.rel_alt,
            "ground_speed": self.vel.ground_speed,
            "vz": self.vel.vz,
            "armed": self.state.armed,
            "mode": self.state.mode,
            "connected": self.state.connected,
            "heading_deg": self.heading_deg,
            "gimbal": {
                "roll_deg": math.degrees(self.gimbal.roll),
                "pitch_deg": math.degrees(self.gimbal.pitch),
                "yaw_deg": math.degrees(self.gimbal.yaw),
            },
            "mission_points": len(self.mission_area),
        }

        fov = self._calculate_camera_fov()
        if fov:
            payload["camera_fov"] = fov
        return payload

    def _offset_latlon(self, lat: float, lon: float, north_m: float, east_m: float) -> Tuple[float, float]:
        """Small-distance offset in meters to new lat/lon."""
        r_earth = 6378137.0
        dlat = north_m / r_earth
        dlon = east_m / (r_earth * math.cos(math.radians(lat))) if math.cos(math.radians(lat)) != 0 else 0.0
        return lat + math.degrees(dlat), lon + math.degrees(dlon)

    # --------------------------
    # Mission area / camera
    # --------------------------

    def handle_camera_control(self, state: str):
        msg = Bool()
        msg.data = (state == "on")
        self.camera_control_pub.publish(msg)
        self.get_logger().info(f"Camera control: {state}")

    def handle_mission_area(self, coordinates: List[List[float]], altitude: float = 50.0, target_plate: Optional[str] = None) -> Tuple[bool, str]:
        """
        Publish mission area polygon to uav_control via 'mission/area' (PolygonStamped).
        coordinates: [[lat, lon], ...] (>=3)
        target_plate: Optional target plate to search for
        """
        # Store and publish target plate
        self.target_plate = target_plate.strip().upper() if target_plate else None
        self._publish_target_plate()
        
        if not coordinates:
            # clear polygon: publish empty polygon (consistent type)
            poly = PolygonStamped()
            poly.header.stamp = self.get_clock().now().to_msg()
            poly.header.frame_id = "map"
            self.mission_area_pub.publish(poly)
            self.mission_area = []
            self.target_plate = None
            self._publish_target_plate()
            self._publish_ws({
                "type": "mission_area_ack",
                "success": True,
                "points": 0,
                "coordinates": [],
                "target_plate": None,
                "message": "Görev alanı temizlendi",
            })
            self.get_logger().info("Mission area cleared")
            return True, "Görev alanı temizlendi"

        if len(coordinates) < 3:
            return False, "En az 3 nokta ile alan seçin"

        poly = PolygonStamped()
        poly.header.stamp = self.get_clock().now().to_msg()
        poly.header.frame_id = "map"

        for lat, lon in coordinates:
            p = Point32()
            p.x = float(lat)
            p.y = float(lon)
            p.z = float(altitude)  # convenient encoding
            poly.polygon.points.append(p)

        self.mission_area_pub.publish(poly)
        self.mission_area = coordinates

        # Generate scan tiles and plan a route across centers
        tiles_count = 0
        route_points = 0
        try:
            # Build axis-aligned rectangle from mission polygon (min/max lat/lon)
            lats = [p[0] for p in coordinates]
            lons = [p[1] for p in coordinates]
            rect_lat_min, rect_lat_max = min(lats), max(lats)
            rect_lon_min, rect_lon_max = min(lons), max(lons)
            rectangle_lla = [
                (rect_lat_min, rect_lon_min),  # BL approx
                (rect_lat_min, rect_lon_max),  # BR
                (rect_lat_max, rect_lon_max),  # TR
                (rect_lat_max, rect_lon_min),  # TL
            ]

            tiles = generate_scan_tiles_lla(
                rectangle_lla=rectangle_lla,
                alt_m=float(altitude),
                fov_h_deg=self.camera_fov_h_deg,
                fov_v_deg=self.camera_fov_v_deg,
                overlap=0.1,
                overshoot_m=0.0,
            )
            tiles_count = len(tiles)
            centers: List[Tuple[float, float, float]] = []
            for tile in tiles:
                center = tile.get("center_lla")
                if not center:
                    continue
                lat, lon = center
                centers.append((float(lat), float(lon), float(altitude)))
            self.route_waypoints = self._plan_route_order(centers)
            route_points = len(self.route_waypoints)
            self.route_index = 0
            self.route_active = route_points > 0
            self.route_last_switch = time.time()
        except Exception as e:
            self.get_logger().warning(f"Tarama alanı üretimi başarısız: {e}")

        plate_msg = f" | Hedef Plaka: {self.target_plate}" if self.target_plate else ""
        self._publish_ws({
            "type": "mission_area_ack",
            "success": True,
            "points": len(coordinates),
            "coordinates": coordinates,
            "tiles": tiles_count,
            "route_points": route_points,
            "target_plate": self.target_plate,
            "message": f"Görev alanı ve tarama rotası oluşturuldu{plate_msg}",
        })
        self.get_logger().info(
            f"Mission area published: {len(coordinates)} pts, alt={altitude}m, tiles={tiles_count}, route={route_points}, target_plate={self.target_plate}"
        )
        return True, f"Görev alanı gönderildi ({len(coordinates)} nokta, {altitude}m). Tarama: {tiles_count} karo, rota: {route_points} nokta{plate_msg}"

    def _publish_target_plate(self):
        """Publish target plate to uav_control."""
        msg = String()
        msg.data = json.dumps({
            "type": "target_plate",
            "plate": self.target_plate
        })
        self.target_plate_pub.publish(msg)
        self.get_logger().info(f"Target plate published: {self.target_plate}")
        
        # Also notify WebSocket clients
        self._publish_ws({
            "type": "target_plate_set",
            "plate": self.target_plate
        })

    def _set_target_plate(self, plate: Optional[str]) -> Tuple[bool, str]:
        """Update target plate from UI command and republish."""
        self.target_plate = plate.strip().upper() if plate else None
        self._publish_target_plate()
        if self.target_plate:
            return True, f"Hedef plaka ayarlandı: {self.target_plate}"
        return True, "Hedef plaka temizlendi"

    # --------------------------
    # Route planning and follow
    # --------------------------

    def _plan_route_order(self, centers: List[Tuple[float, float, float]]) -> List[Tuple[float, float, float]]:
        if not centers:
            return []
        start_lat = self.pos.lat if self.pos.lat != 0.0 else centers[0][0]
        start_lon = self.pos.lon if self.pos.lon != 0.0 else centers[0][1]
        remaining = centers[:]
        route: List[Tuple[float, float, float]] = []
        cur_lat, cur_lon = start_lat, start_lon
        while remaining:
            best_i = 0
            best_d = float("inf")
            for i, (lat, lon, alt) in enumerate(remaining):
                d = gnss_distance(cur_lat, cur_lon, lat, lon)[0]
                if d < best_d:
                    best_d = d
                    best_i = i
            lat, lon, alt = remaining.pop(best_i)
            route.append((lat, lon, alt))
            cur_lat, cur_lon = lat, lon
        return route

    def _route_tick(self):
        if not self.route_active or not self.route_waypoints:
            return
        target_lat, target_lon, target_alt = self.route_waypoints[self.route_index]
        d = float("inf")
        if not (self.pos.lat == 0.0 and self.pos.lon == 0.0):
            d = gnss_distance(self.pos.lat, self.pos.lon, target_lat, target_lon)[0]
        now = time.time()
        if d < self.route_reach_thresh_m:
            if now - self.route_last_switch >= self.route_loiter_s:
                self.route_index += 1
                self.route_last_switch = now
                if self.route_index >= len(self.route_waypoints):
                    self.route_active = False
                    self._publish_ws({"type": "route_state", "active": False, "message": "Tarama rotası tamamlandı"})
                    self.get_logger().info("Route finished")
                    return
                else:
                    self.get_logger().info(f"Route advance to {self.route_index+1}/{len(self.route_waypoints)}")
        else:
            self._publish_setpoint_global(target_lat, target_lon, target_alt)
            self._publish_ws({
                "type": "route_state",
                "active": True,
                "index": self.route_index,
                "remaining": len(self.route_waypoints) - self.route_index,
                "target": [target_lat, target_lon, target_alt],
                "distance_m": d,
            })

    def _publish_setpoint_global(self, lat: float, lon: float, alt: float):
        raw = GlobalPositionTarget()
        raw.coordinate_frame = GlobalPositionTarget.FRAME_GLOBAL_REL_ALT
        raw.type_mask = (
            GlobalPositionTarget.IGNORE_VX |
            GlobalPositionTarget.IGNORE_VY |
            GlobalPositionTarget.IGNORE_VZ |
            GlobalPositionTarget.IGNORE_AFX |
            GlobalPositionTarget.IGNORE_AFY |
            GlobalPositionTarget.IGNORE_AFZ |
            GlobalPositionTarget.IGNORE_YAW |
            GlobalPositionTarget.IGNORE_YAW_RATE
        )
        raw.latitude = float(lat)
        raw.longitude = float(lon)
        raw.altitude = float(alt)
        try:
            raw.header.stamp = self.get_clock().now().to_msg()
            self.setpoint_raw_global_pub.publish(raw)
        except Exception:
            pass
        gps = GeoPoseStamped()
        gps.header.stamp = self.get_clock().now().to_msg()
        gps.header.frame_id = "map"
        gps.pose.position.latitude = float(lat)
        gps.pose.position.longitude = float(lon)
        gps.pose.position.altitude = float(alt)
        try:
            self.setpoint_global_pub.publish(gps)
        except Exception:
            pass

    # --------------------------
    # Gimbal controls
    # --------------------------

    def reset_gimbal(self):
        self.gimbal = GimbalAnglesRad(0.0, 0.0, 0.0)
        zero = Float64()
        zero.data = 0.0
        for _ in range(5):
            self.gimbal_pitch_pub.publish(zero)
            self.gimbal_yaw_pub.publish(zero)
            self.gimbal_roll_pub.publish(zero)
        self._broadcast_gimbal_state()

    def handle_gimbal_delta(self, axis: str, delta_deg: float):
        if axis not in self.gimbal_limits:
            self.get_logger().warning(f"Unknown gimbal axis: {axis}")
            return

        low, high = self.gimbal_limits[axis]
        delta_rad = math.radians(float(delta_deg))

        current = getattr(self.gimbal, axis)
        new_val = max(low, min(high, current + delta_rad))
        setattr(self.gimbal, axis, new_val)

        self._publish_gimbal(axis, new_val)
        self._broadcast_gimbal_state()
        self._publish_gimbal_rc(axis, math.degrees(new_val))
        self._try_send_gimbal_manager()

    def set_gimbal_absolute(self, pitch_deg: Optional[float], yaw_deg: Optional[float], roll_deg: Optional[float]):
        req = {"pitch": pitch_deg, "yaw": yaw_deg, "roll": roll_deg}
        for axis, deg in req.items():
            if deg is None or axis not in self.gimbal_limits:
                continue
            low, high = self.gimbal_limits[axis]
            rad = math.radians(float(deg))
            rad = max(low, min(high, rad))
            setattr(self.gimbal, axis, rad)
            self._publish_gimbal(axis, rad)
            self._publish_gimbal_rc(axis, float(deg))
        self._broadcast_gimbal_state()
        self._try_send_gimbal_manager()

    def _publish_gimbal(self, axis: str, rad_val: float):
        msg = Float64()
        msg.data = float(rad_val)
        pub = {"roll": self.gimbal_roll_pub, "pitch": self.gimbal_pitch_pub, "yaw": self.gimbal_yaw_pub}[axis]
        for _ in range(3):
            pub.publish(msg)
        self.get_logger().info(f"Gimbal {axis} -> {math.degrees(rad_val):.1f} deg")

    def _broadcast_gimbal_state(self):
        self._publish_ws({
            "type": "gimbal_state",
            "roll_deg": math.degrees(self.gimbal.roll),
            "pitch_deg": math.degrees(self.gimbal.pitch),
            "yaw_deg": math.degrees(self.gimbal.yaw),
        })

    def _publish_gimbal_rc(self, axis: str, deg_value: float):
        # RC mapping: roll=RC6, pitch=RC7, yaw=RC8 (zero-based indices 5,6,7)
        idx = {"roll": 5, "pitch": 6, "yaw": 7}.get(axis)
        if idx is None:
            return

        deg_limits = {
            "roll": (-30.0, 30.0),
            "pitch": (-135.0, 45.0),
            "yaw": (-160.0, 160.0),
        }
        lo, hi = deg_limits[axis]
        v = max(lo, min(hi, float(deg_value)))

        def _map(x, in_min, in_max, out_min, out_max):
            return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min

        pwm = int(_map(v, lo, hi, 1100, 1900))
        msg = OverrideRCIn()
        msg.channels = [0] * 18
        msg.channels[idx] = pwm
        for _ in range(3):
            self.rc_override_pub.publish(msg)

    def _try_send_gimbal_manager(self):
        # Fire-and-forget on asyncio loop
        def _schedule():
            asyncio.create_task(self._send_gimbal_manager(
                pitch_deg=math.degrees(self.gimbal.pitch),
                yaw_deg=math.degrees(self.gimbal.yaw),
            ))
        try:
            self.loop.call_soon_threadsafe(_schedule)
        except Exception:
            pass

    async def _send_gimbal_manager(self, pitch_deg: float, yaw_deg: float):
        # MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW = 1000
        if not self.command_long_client.wait_for_service(timeout_sec=0.2):
            return
        req = CommandLong.Request()
        req.command = 1000
        req.confirmation = 0
        req.broadcast = False
        req.param1 = float(pitch_deg)
        req.param2 = float(yaw_deg)
        req.param3 = 0.0
        req.param4 = 0.0
        req.param5 = 0.0
        req.param6 = 0.0
        req.param7 = 0.0
        try:
            async with self._cmd_long_lock:
                fut = self.command_long_client.call_async(req)
                await self._await_future(fut, timeout=2.0)
        except Exception:
            # debug-level; don't spam logs
            pass

    # --------------------------
    # MAVROS command helpers
    # --------------------------

    async def _await_future(self, fut, timeout: float):
        try:
            return await asyncio.wait_for(fut, timeout=timeout)
        except asyncio.TimeoutError:
            raise TimeoutError("Service call timed out")

    async def _set_mode(self, mode: str, timeout: float = 5.0) -> Tuple[bool, str]:
        if not self.set_mode_client.wait_for_service(timeout_sec=2.0):
            return False, "Mod değiştirme servisi bulunamadı"
        req = SetMode.Request()
        req.custom_mode = mode
        fut = self.set_mode_client.call_async(req)
        try:
            resp = await self._await_future(fut, timeout=timeout)
        except TimeoutError:
            return False, f"{mode} modu zaman aşımına uğradı"
        if getattr(resp, "mode_sent", False):
            return True, f"Mod ayarlandı: {mode}"
        return False, f"{mode} moduna geçilemedi"

    async def handle_takeoff_command(self, altitude: float = 10.0) -> Tuple[bool, str]:
        # GUIDED -> ARM -> TAKEOFF (quick)
        ok, msg = await self._set_mode("GUIDED")
        if not ok:
            return False, msg

        if not self.arming_client.wait_for_service(timeout_sec=2.0):
            return False, "Arm servisi bulunamadı"

        arm_req = CommandBool.Request()
        arm_req.value = True
        fut = self.arming_client.call_async(arm_req)
        try:
            resp = await self._await_future(fut, timeout=5.0)
        except TimeoutError:
            return False, "Arm işlemi zaman aşımına uğradı"
        if not getattr(resp, "success", False):
            return False, "Araç arm edilemedi"

        await asyncio.sleep(0.5)  # prevent auto-disarm window

        if not self.takeoff_client.wait_for_service(timeout_sec=2.0):
            return True, "Araç arm edildi - takeoff servisi bulunamadı"

        to_req = CommandTOL.Request()
        to_req.altitude = float(altitude)
        to_req.latitude = 0.0
        to_req.longitude = 0.0
        to_req.min_pitch = 0.0
        to_req.yaw = 0.0

        fut = self.takeoff_client.call_async(to_req)
        try:
            resp = await self._await_future(fut, timeout=10.0)
        except TimeoutError:
            return True, "Araç arm edildi - kalkış komutu zaman aşımı"

        if getattr(resp, "success", False):
            return True, f"Kalkış başlatıldı - {altitude:.1f}m"
        return True, "Araç arm edildi - kalkış komutu başarısız"

    async def handle_start_mission_command(self) -> Tuple[bool, str]:
        return await self.handle_takeoff_command()

    async def handle_rtl_command(self) -> Tuple[bool, str]:
        ok, msg = await self._set_mode("RTL")
        if ok:
            return True, "RTL - Eve dönüş başlatıldı"
        # fallback: MAV_CMD_NAV_RETURN_TO_LAUNCH (20)
        if self.command_long_client.wait_for_service(timeout_sec=1.0):
            try:
                req = CommandLong.Request()
                req.command = 20
                req.confirmation = 0
                async with self._cmd_long_lock:
                    fut = self.command_long_client.call_async(req)
                    resp = await self._await_future(fut, timeout=3.0)
                if getattr(resp, "success", False):
                    return True, "RTL komutu (command_long) gönderildi"
            except Exception:
                pass
        return False, msg

    async def handle_land_command(self) -> Tuple[bool, str]:
        ok, msg = await self._set_mode("LAND")
        if ok:
            return True, "İniş başlatıldı"
        return False, msg

    async def handle_guided_command(self) -> Tuple[bool, str]:
        ok, msg = await self._set_mode("GUIDED")
        if ok:
            return True, "GUIDED mod aktif"
        return False, msg

    async def set_speed_limits_high(self) -> Tuple[bool, str]:
        msgs = []
        ok = True

        # Set WPNAV params (cm/s)
        if self.param_set_client.wait_for_service(timeout_sec=2.0):
            targets = {
                "WPNAV_SPEED": 3000,    # 30 m/s
                "WPNAV_SPEED_UP": 500,  # 5 m/s
                "WPNAV_SPEED_DN": 300,  # 3 m/s
            }
            for name, value in targets.items():
                req = ParamSet.Request()
                req.param_id = name
                req.value = ParamValue(integer=0, real=float(value))
                fut = self.param_set_client.call_async(req)
                try:
                    resp = await self._await_future(fut, timeout=3.0)
                    if getattr(resp, "success", False):
                        msgs.append(f"{name} ok")
                    else:
                        msgs.append(f"{name} başarısız")
                        ok = False
                except TimeoutError:
                    msgs.append(f"{name} zaman aşımı")
                    ok = False
                except Exception as e:
                    msgs.append(f"{name} hata: {e}")
                    ok = False
        else:
            msgs.append("param_set servisi yok")
            ok = False

        # Send MAV_CMD_DO_CHANGE_SPEED (groundspeed)
        if self.command_long_client.wait_for_service(timeout_sec=1.0):
            try:
                req = CommandLong.Request()
                req.command = 178  # MAV_CMD_DO_CHANGE_SPEED
                req.param1 = 1.0   # type: groundspeed
                req.param2 = 10.0  # m/s target speed
                req.param3 = 0.0   # throttle unused
                req.param4 = 0.0
                req.param5 = 0.0
                req.param6 = 0.0
                req.param7 = 0.0
                async with self._cmd_long_lock:
                    fut = self.command_long_client.call_async(req)
                    await self._await_future(fut, timeout=2.0)
                msgs.append("MAV_CMD_DO_CHANGE_SPEED gönderildi")
            except Exception as e:
                msgs.append(f"speed cmd hata: {e}")
                ok = False
        else:
            msgs.append("command_long servisi yok")
            ok = False

        return ok, "; ".join(msgs) if msgs else "Hız komutu gönderildi"

    async def handle_yaw_command(self, heading_deg: float, relative: bool = False, yaw_rate: float = 30.0) -> Tuple[bool, str]:
        if not self.state.armed:
            return False, "Drone arm değil"
        if self.rel_alt < 1.0:
            return False, "Drone havada değil"

        if not self.command_long_client.wait_for_service(timeout_sec=1.0):
            return False, "Yaw komut servisi yok"

        direction = -1.0 if heading_deg < 0 else 1.0
        target = abs(float(heading_deg))

        req = CommandLong.Request()
        req.command = 115  # MAV_CMD_CONDITION_YAW
        req.param1 = target
        req.param2 = float(abs(yaw_rate))
        req.param3 = direction
        req.param4 = 1.0 if relative else 0.0
        req.param5 = 0.0
        req.param6 = 0.0
        req.param7 = 0.0

        try:
            async with self._cmd_long_lock:
                fut = self.command_long_client.call_async(req)
                resp = await self._await_future(fut, timeout=3.0)
            if getattr(resp, "success", False):
                return True, f"Yaw {target:.1f}° komutu gönderildi"
            return False, "Yaw komutu başarısız"
        except TimeoutError:
            return False, "Yaw komutu zaman aşımı"
        except Exception as e:
            return False, f"Yaw hatası: {e}"

    async def handle_change_altitude(self, target_alt: float) -> Tuple[bool, str]:
        if target_alt is None or target_alt < 1.0:
            return False, "Hedef irtifa geçersiz"
        if (self.pos.lat == 0.0 and self.pos.lon == 0.0):
            return False, "GPS konumu alınamadı"
        if not self.state.armed:
            return False, "Drone arm değil"

        # Ensure GUIDED
        if self.state.mode != "GUIDED":
            ok, msg = await self._set_mode("GUIDED")
            if not ok:
                return False, msg
            await asyncio.sleep(0.2)

        msg = GlobalPositionTarget()
        msg.coordinate_frame = GlobalPositionTarget.FRAME_GLOBAL_REL_ALT
        msg.type_mask = (
            GlobalPositionTarget.IGNORE_VX |
            GlobalPositionTarget.IGNORE_VY |
            GlobalPositionTarget.IGNORE_VZ |
            GlobalPositionTarget.IGNORE_AFX |
            GlobalPositionTarget.IGNORE_AFY |
            GlobalPositionTarget.IGNORE_AFZ |
            GlobalPositionTarget.IGNORE_YAW |
            GlobalPositionTarget.IGNORE_YAW_RATE
        )
        msg.latitude = float(self.pos.lat)
        msg.longitude = float(self.pos.lon)
        msg.altitude = float(target_alt)

        for _ in range(30):  # ~3s @10Hz
            msg.header.stamp = self.get_clock().now().to_msg()
            self.setpoint_raw_global_pub.publish(msg)
            await asyncio.sleep(0.1)

        self._publish_ws({"type": "status", "uav_status": f"İrtifa {target_alt:.1f}m hedeflendi", "success": True})
        return True, f"İrtifa {target_alt:.1f}m hedeflendi"

    async def handle_nudge_command(self, direction: str, step_m: float = 1.0) -> Tuple[bool, str]:
        if not direction:
            return False, "Yön belirtilmedi"

        if (self.pos.lat == 0.0 and self.pos.lon == 0.0):
            return False, "GPS konumu alınamadı"
        if not self.state.armed:
            return False, "Drone arm değil"

        try:
            step = float(step_m)
        except Exception:
            step = 1.0
        step = max(0.1, min(step, 20.0))

        base_alt = max(self.rel_alt, 1.0)
        heading_rad = math.radians(self.heading_deg)

        dir_lower = direction.lower()
        delta_n = 0.0
        delta_e = 0.0
        delta_alt = 0.0

        # Body-forward relative to current heading
        forward_ne = (math.cos(heading_rad), math.sin(heading_rad))
        right_ne = (math.cos(heading_rad + math.pi / 2.0), math.sin(heading_rad + math.pi / 2.0))

        if dir_lower in ("forward", "ileri"):
            delta_n, delta_e = forward_ne
        elif dir_lower in ("back", "backward", "geri"):
            delta_n, delta_e = -forward_ne[0], -forward_ne[1]
        elif dir_lower in ("right", "sag", "sağ"):
            delta_n, delta_e = right_ne
        elif dir_lower in ("left", "sol"):
            delta_n, delta_e = -right_ne[0], -right_ne[1]
        elif dir_lower in ("north", "kuzey"):
            delta_n, delta_e = 1.0, 0.0
        elif dir_lower in ("south", "guney", "güney"):
            delta_n, delta_e = -1.0, 0.0
        elif dir_lower in ("east", "dogu", "doğu"):
            delta_n, delta_e = 0.0, 1.0
        elif dir_lower in ("west", "bati", "batı"):
            delta_n, delta_e = 0.0, -1.0
        elif dir_lower in ("up", "yukari", "yukarı"):
            delta_alt = step
        elif dir_lower in ("down", "asagi", "aşağı"):
            delta_alt = -step
        else:
            return False, f"Bilinmeyen yön: {direction}"

        target_alt = max(0.5, base_alt + delta_alt)

        lat, lon = self.pos.lat, self.pos.lon
        if delta_n != 0.0 or delta_e != 0.0:
            lat, lon = self._offset_latlon(lat, lon, delta_n * step, delta_e * step)

        success, message = await self.handle_goto_command(lat, lon, target_alt)
        note = f" (adım {step:.2f}m, yön {dir_lower})"
        return success, (message + note) if message else f"Nudge {dir_lower}: {step:.2f}m"

    async def handle_goto_command(self, lat: float, lon: float, alt: Optional[float], heading_deg: Optional[float] = None) -> Tuple[bool, str]:
        lat = float(lat)
        lon = float(lon)
        if alt is None:
            alt = max(self.rel_alt, 5.0)
        alt = float(alt)
        heading_deg = float(heading_deg) if heading_deg is not None else None
        if heading_deg is not None:
            heading_deg = (heading_deg % 360.0 + 360.0) % 360.0

        if (self.pos.lat == 0.0 and self.pos.lon == 0.0):
            return False, "GPS konumu alınamadı"
        if not self.state.armed:
            return False, "Drone arm değil! Önce kalkış yapın."
        if self.rel_alt < 2.0:
            return False, "Drone havada değil! Önce kalkış yapın."

        # Ensure GUIDED
        if self.state.mode != "GUIDED":
            ok, msg = await self._set_mode("GUIDED")
            if not ok:
                return False, msg
            await asyncio.sleep(0.5)

        # Try DO_REPOSITION (192) first
        sent = False
        if self.command_long_client.wait_for_service(timeout_sec=1.0):
            try:
                req = CommandLong.Request()
                req.command = 192
                req.confirmation = 0
                req.param1 = lat
                req.param2 = lon
                req.param3 = alt
                req.param4 = 0.0
                req.param5 = 0.0
                req.param6 = 0.0
                req.param7 = 0.0
                async with self._cmd_long_lock:
                    fut = self.command_long_client.call_async(req)
                    resp = await self._await_future(fut, timeout=3.0)
                sent = bool(getattr(resp, "success", False))
            except Exception:
                sent = False

        if not sent:
            # Fallback: burst setpoint_raw/global
            sp = GlobalPositionTarget()
            sp.coordinate_frame = GlobalPositionTarget.FRAME_GLOBAL_REL_ALT
            sp.type_mask = (
                GlobalPositionTarget.IGNORE_VX |
                GlobalPositionTarget.IGNORE_VY |
                GlobalPositionTarget.IGNORE_VZ |
                GlobalPositionTarget.IGNORE_AFX |
                GlobalPositionTarget.IGNORE_AFY |
                GlobalPositionTarget.IGNORE_AFZ |
                GlobalPositionTarget.IGNORE_YAW |
                GlobalPositionTarget.IGNORE_YAW_RATE
            )
            sp.latitude = lat
            sp.longitude = lon
            sp.altitude = alt
            for _ in range(50):  # 5s @10Hz
                sp.header.stamp = self.get_clock().now().to_msg()
                self.setpoint_raw_global_pub.publish(sp)
                await asyncio.sleep(0.1)

        self._publish_ws({"type": "waypoint_set", "lat": lat, "lon": lon, "alt": alt, "heading": heading_deg})

        yaw_note = ""
        if heading_deg is not None:
            yaw_ok, yaw_msg = await self.handle_yaw_command(heading_deg=heading_deg, relative=False)
            yaw_note = f" | Yaw {heading_deg:.1f}° hedeflendi" if yaw_ok else f" | Yaw başarısız: {yaw_msg}"

        return True, f"Hedefe gidiliyor: {lat:.6f}, {lon:.6f} ({alt:.0f}m){yaw_note}"

    # --------------------------
    # YOLO and Detection Commands
    # --------------------------

    async def handle_yolo_toggle(self, enable: bool) -> Tuple[bool, str]:
        """Toggle YOLO detection on/off."""
        self.get_logger().info(f"YOLO toggle requested: enable={enable}")
        
        if not self.yolo_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error("YOLO service not available at 'video_stream_detector/enable_yolo'")
            return False, "YOLO servisi bulunamadı (video_stream_detector/enable_yolo). Video stream detector çalışıyor mu?"

        req = SetBool.Request()
        req.data = bool(enable)
        self.get_logger().info(f"Sending YOLO toggle request: {req.data}")
        fut = self.yolo_client.call_async(req)
        try:
            resp = await self._await_future(fut, timeout=5.0)
            self.get_logger().info(f"YOLO toggle response: success={getattr(resp, 'success', False)}")
            if getattr(resp, "success", False):
                state = "Açık" if enable else "Kapalı"
                return True, f"YOLO: {state} - {getattr(resp, 'message', '')}"
            return False, getattr(resp, "message", "YOLO toggle başarısız")
        except TimeoutError:
            self.get_logger().error("YOLO toggle timed out")
            return False, "YOLO toggle zaman aşımına uğradı"
        except Exception as e:
            self.get_logger().error(f"YOLO toggle error: {e}")
            return False, f"YOLO toggle hatası: {e}"

    async def handle_ocr_toggle(self, enable: bool) -> Tuple[bool, str]:
        """Toggle OCR on/off in video_stream_detector."""
        self.get_logger().info(f"OCR toggle requested: enable={enable}")

        if not self.ocr_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error("OCR service not available at 'video_stream_detector/enable_ocr'")
            return False, "OCR servisi bulunamadı (video_stream_detector/enable_ocr)"

        req = SetBool.Request()
        req.data = bool(enable)
        fut = self.ocr_client.call_async(req)
        try:
            resp = await self._await_future(fut, timeout=5.0)
            if getattr(resp, "success", False):
                state = "Açık" if enable else "Kapalı"
                return True, f"OCR: {state} - {getattr(resp, 'message', '')}"
            return False, getattr(resp, "message", "OCR toggle başarısız")
        except TimeoutError:
            return False, "OCR toggle zaman aşımı"
        except Exception as e:
            return False, f"OCR toggle hatası: {e}"

    async def handle_yaw_est_toggle(self, enable: bool) -> Tuple[bool, str]:
        """Toggle yaw estimation on/off in video_stream_detector."""
        self.get_logger().info(f"Yaw estimation toggle requested: enable={enable}")

        if not self.yaw_est_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error("Yaw estimation service not available at 'video_stream_detector/enable_yaw_estimation'")
            return False, "Yaw estimation servisi bulunamadı (video_stream_detector/enable_yaw_estimation)"

        req = SetBool.Request()
        req.data = bool(enable)
        fut = self.yaw_est_client.call_async(req)
        try:
            resp = await self._await_future(fut, timeout=5.0)
            if getattr(resp, "success", False):
                state = "Açık" if enable else "Kapalı"
                return True, f"Yaw tahmini: {state} - {getattr(resp, 'message', '')}"
            return False, getattr(resp, "message", "Yaw tahmini toggle başarısız")
        except TimeoutError:
            return False, "Yaw tahmini toggle zaman aşımı"
        except Exception as e:
            return False, f"Yaw tahmini toggle hatası: {e}"

    async def handle_travel_cars_command(self) -> Tuple[bool, str]:
        """Start traveling to detected cars (uses current route)."""
        if not self.route_waypoints:
            return False, "Rota hazırlanmadı. Önce görev alanı seçin."

        if self.route_active:
            return False, "Rota zaten aktif"

        if not self.state.armed:
            return False, "Drone arm değil! Önce kalkış yapın."

        if self.rel_alt < 2.0:
            return False, "Drone havada değil! Önce kalkış yapın."

        # Start the route
        self.route_index = 0
        self.route_active = True
        self.route_last_switch = time.time()
        self._publish_ws({
            "type": "route_state",
            "active": True,
            "message": "Araba tespiti rotası başlatıldı",
            "points": len(self.route_waypoints),
        })
        self.get_logger().info(f"Travel cars: Starting route with {len(self.route_waypoints)} waypoints")
        return True, f"Araba tespiti rotası başlatıldı ({len(self.route_waypoints)} nokta)"


# --------------------------
# aiohttp handlers
# --------------------------

async def index_handler(request: web.Request):
    text = pkg_resources.read_text("map_interface.web", "index.html")
    return web.Response(text=text, content_type="text/html")


async def status_handler(request: web.Request):
    node: MapServerNode = request.app["ros_node"]
    payload = node._build_drone_payload()
    payload["mission_area"] = node.mission_area
    return web.json_response(payload)

async def asset_handler(request: web.Request):
    name = request.match_info["name"]
    try:
        data = pkg_resources.read_text("map_interface.web", name)
    except Exception:
        return web.Response(status=404)

    if name.endswith(".js"):
        return web.Response(text=data, content_type="application/javascript")
    if name.endswith(".css"):
        return web.Response(text=data, content_type="text/css")
    return web.Response(text=data)


async def ws_handler(request: web.Request):
    node: MapServerNode = request.app["ros_node"]

    ws = web.WebSocketResponse(heartbeat=10.0)
    await ws.prepare(request)
    node.ws_clients.add(ws)

    # initial state
    init_payload = node._build_drone_payload()
    init_payload["type"] = "initial_state"
    init_payload["mission_area"] = node.mission_area
    init_payload["target_plate"] = node.target_plate
    await ws.send_str(json.dumps(init_payload))
    if node.latest_geolocated:
        await ws.send_str(json.dumps(node.latest_geolocated))
    if node.latest_route_state:
        await ws.send_str(json.dumps(node.latest_route_state))
    if node.latest_car_detections:
        await ws.send_str(json.dumps(node.latest_car_detections))

    try:
        async for msg in ws:
            if msg.type != web.WSMsgType.TEXT:
                continue

            try:
                data = json.loads(msg.data)
            except json.JSONDecodeError:
                node.get_logger().warning(f"Invalid JSON from client: {msg.data}")
                continue

            msg_type = data.get("type")

            # ---- mission area ----
            if msg_type == "mission_area":
                coords = data.get("coordinates", [])
                alt = float(data.get("altitude", 50.0))
                target_plate = data.get("target_plate")
                success, message = node.handle_mission_area(coords, altitude=alt, target_plate=target_plate)
                await ws.send_str(json.dumps({"type": "status", "uav_status": message, "success": success}))
                continue

            # ---- command ----
            if msg_type != "command":
                continue

            command = data.get("command")

            if command == "takeoff":
                altitude = float(data.get("altitude", 10.0))
                success, message = await node.handle_takeoff_command(altitude)
                await ws.send_str(json.dumps({"type": "status", "uav_status": message, "success": success}))

            elif command == "start_mission":
                success, message = await node.handle_start_mission_command()
                await ws.send_str(json.dumps({"type": "status", "uav_status": message, "success": success}))

            elif command == "goto":
                lat = data.get("lat")
                lon = data.get("lon")
                alt = data.get("alt")
                heading = data.get("heading")
                if lat is None or lon is None:
                    await ws.send_str(json.dumps({"type": "status", "uav_status": "Geçersiz koordinatlar", "success": False}))
                else:
                    try:
                        heading = float(heading) if heading is not None else None
                    except Exception:
                        heading = None
                    success, message = await node.handle_goto_command(lat, lon, alt, heading)
                    await ws.send_str(json.dumps({"type": "status", "uav_status": message, "success": success}))

            elif command == "rtl":
                success, message = await node.handle_rtl_command()
                await ws.send_str(json.dumps({"type": "status", "uav_status": message, "success": success}))

            elif command == "land":
                success, message = await node.handle_land_command()
                await ws.send_str(json.dumps({"type": "status", "uav_status": message, "success": success}))

            elif command == "guided":
                success, message = await node.handle_guided_command()
                await ws.send_str(json.dumps({"type": "status", "uav_status": message, "success": success}))

            elif command == "speed_high":
                success, message = await node.set_speed_limits_high()
                await ws.send_str(json.dumps({"type": "status", "uav_status": message, "success": success}))

            elif command == "change_alt":
                target_alt = data.get("altitude") or data.get("alt")
                try:
                    target_alt = float(target_alt)
                except Exception:
                    target_alt = None
                success, message = await node.handle_change_altitude(target_alt)
                await ws.send_str(json.dumps({"type": "status", "uav_status": message, "success": success}))

            elif command == "nudge":
                direction = data.get("direction")
                step = data.get("step", 1.0)
                success, message = await node.handle_nudge_command(direction, step)
                await ws.send_str(json.dumps({"type": "status", "uav_status": message, "success": success}))

            elif command == "yaw":
                heading = data.get("heading")
                relative = bool(data.get("relative", False))
                yaw_rate = float(data.get("yaw_rate", 30.0))
                try:
                    heading = float(heading)
                except Exception:
                    heading = None
                if heading is None:
                    await ws.send_str(json.dumps({"type": "status", "uav_status": "Geçersiz heading", "success": False}))
                else:
                    success, message = await node.handle_yaw_command(heading_deg=heading, relative=relative, yaw_rate=yaw_rate)
                    await ws.send_str(json.dumps({"type": "status", "uav_status": message, "success": success}))

            elif command == "camera":
                state = data.get("state", "off")
                node.handle_camera_control(state)

            elif command == "gimbal":
                axis = data.get("axis")
                delta_deg = float(data.get("delta_deg", 0.0))
                if axis:
                    node.handle_gimbal_delta(axis, delta_deg)

            elif command == "gimbal_center":
                node.reset_gimbal()

            elif command == "gimbal_set":
                pitch = data.get("pitch")
                yaw = data.get("yaw")
                roll = data.get("roll")
                pitch = float(pitch) if pitch is not None else None
                yaw = float(yaw) if yaw is not None else None
                roll = float(roll) if roll is not None else None
                node.set_gimbal_absolute(pitch, yaw, roll)

            elif command == "yolo_toggle":
                enable = bool(data.get("enable", False))
                success, message = await node.handle_yolo_toggle(enable)
                await ws.send_str(json.dumps({"type": "status", "uav_status": message, "success": success}))

            elif command == "ocr_toggle":
                enable = bool(data.get("enable", False))
                success, message = await node.handle_ocr_toggle(enable)
                await ws.send_str(json.dumps({"type": "status", "uav_status": message, "success": success}))

            elif command == "yaw_est_toggle":
                enable = bool(data.get("enable", False))
                success, message = await node.handle_yaw_est_toggle(enable)
                await ws.send_str(json.dumps({"type": "status", "uav_status": message, "success": success}))

            elif command == "set_target_plate":
                plate = data.get("plate")
                success, message = node._set_target_plate(plate)
                await ws.send_str(json.dumps({"type": "status", "uav_status": message, "success": success}))

            elif command == "cancel_mission":
                if not node.cancel_mission_client.wait_for_service(timeout_sec=1.5):
                    await ws.send_str(json.dumps({"type": "status", "uav_status": "cancel_mission servisi yok", "success": False}))
                else:
                    req = SetBool.Request()
                    req.data = True
                    fut = node.cancel_mission_client.call_async(req)
                    try:
                        resp = await node._await_future(fut, timeout=4.0)
                        success = bool(getattr(resp, "success", False))
                        message = getattr(resp, "message", "") or "Görev iptal edildi"
                        await ws.send_str(json.dumps({"type": "status", "uav_status": message, "success": success}))
                    except Exception as e:
                        await ws.send_str(json.dumps({"type": "status", "uav_status": f"cancel_mission hata: {e}", "success": False}))

            elif command == "travel_cars":
                # Call uav_control travel_cars service
                if not node.travel_cars_client.wait_for_service(timeout_sec=1.5):
                    await ws.send_str(json.dumps({"type": "status", "uav_status": "travel_cars servisi yok", "success": False}))
                else:
                    req = SetBool.Request()
                    req.data = True
                    fut = node.travel_cars_client.call_async(req)
                    try:
                        resp = await node._await_future(fut, timeout=4.0)
                        success = bool(getattr(resp, "success", False))
                        message = getattr(resp, "message", "") or "travel_cars yanıtı"
                        await ws.send_str(json.dumps({"type": "status", "uav_status": message, "success": success}))
                    except Exception as e:
                        await ws.send_str(json.dumps({"type": "status", "uav_status": f"travel_cars hata: {e}", "success": False}))

            elif command == "record":
                enable = bool(data.get("enable", False))
                if not node.record_client.wait_for_service(timeout_sec=1.5):
                    await ws.send_str(json.dumps({"type": "status", "uav_status": "record servisi yok", "success": False}))
                else:
                    req = SetBool.Request()
                    req.data = enable
                    fut = node.record_client.call_async(req)
                    try:
                        resp = await node._await_future(fut, timeout=4.0)
                        success = bool(getattr(resp, "success", False))
                        message = getattr(resp, "message", "") or ("Kayıt başlatıldı" if enable else "Kayıt durduruldu")
                        await ws.send_str(json.dumps({"type": "status", "uav_status": message, "success": success}))
                    except Exception as e:
                        await ws.send_str(json.dumps({"type": "status", "uav_status": f"Kayıt hata: {e}", "success": False}))

    finally:
        try:
            node.ws_clients.remove(ws)
        except KeyError:
            pass

    return ws


async def start_web_app(node: MapServerNode, host: str = "0.0.0.0", port: int = 8080):
    app = web.Application()
    app["ros_node"] = node

    app.router.add_get("/", index_handler)
    app.router.add_get("/ws", ws_handler)
    app.router.add_get("/assets/{name}", asset_handler)
    app.router.add_get("/status", status_handler)

    runner = web.AppRunner(app)
    await runner.setup()
    site = web.TCPSite(runner, host=host, port=port)
    await site.start()
    node.get_logger().info(f"Map web UI running at http://{host}:{port}/")


# --------------------------
# main
# --------------------------

def main():
    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)

    rclpy.init()
    node = MapServerNode(loop)

    # Spin ROS in background thread
    def _spin():
        try:
            rclpy.spin(node)
        except ExternalShutdownException:
            node.get_logger().info("Spin stopped (ExternalShutdownException)")
        except Exception as e:
            node.get_logger().warning(f"Spin thread exited: {e}")

    spin_thread = threading.Thread(target=_spin, daemon=True)
    spin_thread.start()

    try:
        loop.run_until_complete(start_web_app(node))
        loop.run_forever()
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info("Shutting down map server")
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
        try:
            loop.stop()
            loop.close()
        except Exception:
            pass
        spin_thread.join(timeout=1.0)


if __name__ == "__main__":
    main()
