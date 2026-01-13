#!/usr/bin/env python3
"""
Video Stream Detector - Video + YOLO Detection Only

- Opens video source (file, webcam, ROS2 topic, UDP)
- Optionally runs YOLO for object detection
- Publishes detections to 'video_stream_detector/detections' ROS2 topic
- Receives enable/disable YOLO commands via ROS2 service
"""

import argparse
import json
import os
import sys
import threading
import time
from collections import deque

import cv2
import numpy as np
import socket
import struct
import base64


try:
    from ultralytics import YOLO
    YOLO_AVAILABLE = True
except ImportError:
    YOLO_AVAILABLE = False

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image
    from std_msgs.msg import String, Bool
    from std_srvs.srv import SetBool
    ROS2_AVAILABLE = True
except ImportError:
    ROS2_AVAILABLE = False


# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------

DEFAULT_HORIZONTAL_FOV = 114.59
DEFAULT_VERTICAL_FOV = 99.23


# ---------------------------------------------------------------------------
# ROS2 Node (Optional)
# ---------------------------------------------------------------------------

class VideoStreamDetectorNode(Node):
    """ROS2 node for video streaming and detection publishing."""

    def __init__(self):
        super().__init__("video_stream_detector")
        
        self.enable_yolo_flag = False
        self.enable_ocr_flag = False
        self.enable_yaw_flag = False
        self.record_flag = False
        self.frame_to_publish = None
        self.frame_lock = threading.Lock()
        
        # Publishers
        self.detections_pub = self.create_publisher(String, "video_stream_detector/detections", 10)
        self.status_pub = self.create_publisher(String, "video_stream_detector/status", 10)
        
        # Services
        self.enable_yolo_srv = self.create_service(
            SetBool, "video_stream_detector/enable_yolo", self._enable_yolo_callback
        )
        self.record_srv = self.create_service(
            SetBool, "video_stream_detector/record", self._record_callback
        )
        self.enable_ocr_srv = self.create_service(
            SetBool, "video_stream_detector/enable_ocr", self._enable_ocr_callback
        )
        self.enable_yaw_srv = self.create_service(
            SetBool, "video_stream_detector/enable_yaw_estimation", self._enable_yaw_callback
        )
        
        self.get_logger().info("Video Stream Detector node initialized")

    def _enable_yolo_callback(self, request, response):
        self.enable_yolo_flag = request.data
        response.success = True
        response.message = f"YOLO {'enabled' if request.data else 'disabled'}"
        self.get_logger().info(response.message)
        return response

    def _enable_ocr_callback(self, request, response):
        self.enable_ocr_flag = request.data
        response.success = True
        response.message = f"OCR {'enabled' if request.data else 'disabled'}"
        self.get_logger().info(response.message)
        return response

    def _enable_yaw_callback(self, request, response):
        self.enable_yaw_flag = request.data
        response.success = True
        response.message = f"Yaw estimation {'enabled' if request.data else 'disabled'}"
        self.get_logger().info(response.message)
        return response

    def _record_callback(self, request, response):
        self.record_flag = request.data
        response.success = True
        response.message = f"Kayıt {'başlatıldı' if request.data else 'durduruldu'}"
        self.get_logger().info(response.message)
        return response

    def publish_detections(self, frame_shape, detections_list):
        """Publish detections as JSON."""
        try:
            filtered = [
                d for d in detections_list
                if str(d.get("cls_name", "")).lower() != "tree"
            ]
            data = {
                "frame_shape": list(frame_shape[:2]),
                "detections": filtered,
            }
            msg = String()
            msg.data = json.dumps(data)
            self.detections_pub.publish(msg)
        except Exception as e:
            self.get_logger().warning(f"Failed to publish detections: {e}")

    def publish_status(self, status_dict):
        """Publish status."""
        try:
            msg = String()
            msg.data = json.dumps(status_dict)
            self.status_pub.publish(msg)
        except Exception as e:
            self.get_logger().warning(f"Failed to publish status: {e}")

    def ros2_image_callback(self, msg):
        """Receive image from ROS2 topic."""
        try:
            dtype = np.uint8 if "16" not in msg.encoding else np.uint16
            img = np.frombuffer(msg.data, dtype=dtype)
            if len(img) == 0:
                return
            
            num_pixels = msg.height * msg.width
            channels = len(img) // num_pixels if num_pixels > 0 else 1
            if channels == 0:
                channels = 1
            
            try:
                img = img.reshape((msg.height, msg.width, channels))
            except ValueError:
                img = img.reshape((msg.height, msg.width))
                img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
            
            if channels >= 3 and "rgb" in msg.encoding.lower():
                img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            
            if len(img.shape) == 2:
                img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
            
            with self.frame_lock:
                self.frame_to_publish = img
        except Exception as e:
            self.get_logger().error(f"ROS2 image decode error: {e}")


# ---------------------------------------------------------------------------
# Video Stream Detector
# ---------------------------------------------------------------------------

class VideoStreamDetector:
    """Detects objects in video streams and publishes detections."""

    def __init__(
        self,
        source,
        enable_yolo=False,
        model_path="yolov8n.pt",
        imgsz=640,
        confidence=0.25,
        target_fps=30,
        class_filter=None,
        cars_only=False,
        horizontal_fov=114.6,
        vertical_fov=98.8,
        enable_ocr=True,
        external_ocr_host=None,
        external_ocr_port=0,
        external_ocr_timeout=1.0,
    ):
        self.source = source
        self.enable_yolo = enable_yolo
        self.enable_ocr = enable_ocr
        self.enable_yaw_estimation = False
        self.model_path = model_path
        self.imgsz = imgsz
        self.confidence = confidence
        self.target_fps = target_fps
        self.show_fps = True

        self.class_filter = class_filter or []
        if cars_only:
            self.class_filter.append("car")
        self.class_ids_filter = None

        self.horizontal_fov = horizontal_fov if horizontal_fov != 114.6 else DEFAULT_HORIZONTAL_FOV
        self.vertical_fov = vertical_fov if vertical_fov != 98.8 else DEFAULT_VERTICAL_FOV

        self.external_ocr_host = external_ocr_host
        self.external_ocr_port = external_ocr_port
        self.external_ocr_timeout = external_ocr_timeout

        self.cap = None
        self.use_ros2 = False
        self.ros2_node = None
        self.latest_frame = None
        self.frame_lock = threading.Lock()

        self.model = None

        # Recording
        self.record_active = False
        self.record_frame_count = 0
        self.record_dir = os.path.join(os.getcwd(), "captures")
        self.last_record_time = 0  # Yarım saniyede bir kaydet kontrolü için
        self.record_interval = 0.5  # Kayıt aralığı (saniye)
        os.makedirs(self.record_dir, exist_ok=True)

        self.fps_history = deque(maxlen=30)
        self.last_frame_time = time.time()
        self.current_fps = 0.0
        self.frame_count = 0
        self.running = True

        # OCR reuse / cooldown
        self.last_ocr_bbox = None
        self.last_ocr_text = None
        self.last_ocr_conf = 0.0
        self.last_ocr_time = 0.0
        self.ocr_cooldown = 0.7  # saniye
        self.ocr_min_iou = 0.65
        self.ocr_inflight = False

    # --------------------------
    # Setup
    # --------------------------

    def setup(self):
        print("=== Video Stream Detector ===")
        print(f"Source: {self.source}")
        print(f"YOLO: {'ENABLED' if self.enable_yolo else 'DISABLED'}")
        if self.enable_yolo:
            print(f"  Model: {self.model_path}")
            print(f"  Conf: {self.confidence}, imgsz: {self.imgsz}")
            if self.class_filter:
                print(f"  Classes: {', '.join(self.class_filter)}")
        print(f"Target FPS: {self.target_fps}")
        ocr_mode = "external" if self.external_ocr_host else "local"
        if self.external_ocr_host and not self.enable_ocr:
            # external host requested but OCR flag off -> turn on automatically
            self.enable_ocr = True
        print(f"OCR: {'ENABLED' if self.enable_ocr else 'DISABLED'} ({ocr_mode})")
        if self.external_ocr_host:
            print(f"  OCR server: {self.external_ocr_host}:{self.external_ocr_port} (timeout {self.external_ocr_timeout}s)")
        else:
            print("  External OCR host required")

        self.cap = self._open_video_source()

        if self.use_ros2:
            print("[OK] ROS2 topic mode")
        elif self.cap is None or not self.cap.isOpened():
            print(f"[ERROR] Failed to open video source: {self.source}")
            return False
        else:
            print("[OK] Video source opened")

        if self.enable_yolo:
            if not self._load_yolo_model():
                self.enable_yolo = False

        if self.enable_ocr and not self.external_ocr_host:
            print("[ERROR] External OCR host required (set --external-ocr-host)")
            self.enable_ocr = False

        print("\nKeys: q=quit, y=toggle YOLO, f=toggle FPS display\n")
        return True

    def _is_ros2_topic(self, source):
        return source.startswith("/")

    def _open_video_source(self):
        source = self.source

        if self._is_ros2_topic(source):
            if not ROS2_AVAILABLE:
                print("[ERROR] ROS2 required for topic mode")
                return None
            print(f"[INFO] ROS2 topic mode: {source}")
            self.use_ros2 = True
            return "ros2"

        if source.isdigit():
            return cv2.VideoCapture(int(source))

        if source.startswith("udp://"):
            parts = source.replace("udp://", "").split(":")
            port = int(parts[1]) if len(parts) > 1 else 5600
            gst_pipeline = (
                f"udpsrc port={port} "
                f"! application/x-rtp,encoding-name=H264,payload=96 "
                f"! rtph264depay ! h264parse ! avdec_h264 "
                f"! videoconvert ! video/x-raw,format=BGR ! appsink drop=1"
            )
            print(f"[INFO] GStreamer pipeline: {gst_pipeline}")
            cap = cv2.VideoCapture(gst_pipeline, cv2.CAP_GSTREAMER)
            if not cap.isOpened():
                print("[WARN] H264 pipeline failed, trying simple UDP")
                gst_simple = f"udpsrc port={port} ! decodebin ! videoconvert ! appsink"
                cap = cv2.VideoCapture(gst_simple, cv2.CAP_GSTREAMER)
            return cap

        if source.startswith("rtsp://"):
            return cv2.VideoCapture(source, cv2.CAP_FFMPEG)

        return cv2.VideoCapture(source)


        # --------------------------
    # Yaw from bbox (GrabCut + minAreaRect)
    # --------------------------

    def _yaw_deg_from_mask(self, mask01):
        """
        mask01: uint8, 0/1 mask
        Returns yaw_deg in [0, 180) relative to image 'north/up' (negative Y axis).
        """
        m = (mask01.astype(np.uint8) * 255)
        # cleanup
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, k, iterations=1)
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, k, iterations=2)

        cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not cnts:
            return None

        c = max(cnts, key=cv2.contourArea)
        if cv2.contourArea(c) < 80:  # çok küçük maskeleri ele
            return None

        rect = cv2.minAreaRect(c)  # ((cx,cy),(w,h),angle)
        box = cv2.boxPoints(rect)  # 4x2 float
        box = np.int32(box)

        # En uzun kenarı bul
        edges = []
        for i in range(4):
            p1 = box[i]
            p2 = box[(i + 1) % 4]
            v = (p2 - p1).astype(np.float32)
            edges.append((np.linalg.norm(v), p1, p2))
        edges.sort(key=lambda x: x[0], reverse=True)
        _, p1, p2 = edges[0]

        v = (p2 - p1).astype(np.float32)
        vx, vy = float(v[0]), float(v[1])

        # "North/up" = -Y ekseni olsun: yaw = atan2(East(+x), North(-y))
        yaw = np.degrees(np.arctan2(vx, -vy))  # [-180, 180]
        yaw = yaw % 180.0  # ön/arka yok -> 0..180

        return float(yaw)

    def _estimate_yaw_from_bbox_grabcut(self, bgr_frame, x1, y1, x2, y2):
        """
        GrabCut with rect-init inside bbox, then OBB yaw in degrees.
        Uses only pixels; no need for segmentation training.
        """
        h, w = bgr_frame.shape[:2]
        x1 = int(max(0, min(w - 2, x1)))
        y1 = int(max(0, min(h - 2, y1)))
        x2 = int(max(x1 + 2, min(w, x2)))
        y2 = int(max(y1 + 2, min(h, y2)))

        roi = bgr_frame[y1:y2, x1:x2]
        if roi.size == 0:
            return None

        rh, rw = roi.shape[:2]
        if rh < 20 or rw < 20:
            return None

        # GrabCut: bbox içine biraz margin ile "foreground" varsay
        margin = max(2, int(0.08 * min(rw, rh)))
        rect = (margin, margin, max(2, rw - 2 * margin), max(2, rh - 2 * margin))

        gc_mask = np.zeros((rh, rw), np.uint8)
        bgdModel = np.zeros((1, 65), np.float64)
        fgdModel = np.zeros((1, 65), np.float64)

        try:
            cv2.grabCut(roi, gc_mask, rect, bgdModel, fgdModel, 3, cv2.GC_INIT_WITH_RECT)
        except Exception:
            return None

        # 1=FG, 3=ProbFG
        mask01 = np.where((gc_mask == cv2.GC_FGD) | (gc_mask == cv2.GC_PR_FGD), 1, 0).astype(np.uint8)

        return self._yaw_deg_from_mask(mask01)

    # --------------------------
    # Frame Processing
    # --------------------------

    def process_frame(self, frame, raw_frame=None):
        """Run YOLO on frame, return detections. raw_frame used for clean OCR crops."""
        inference_ms = 0.0
        detections = []
        ocr_ms = 0.0
        plate_targets = []

        # Sync enable flag with ROS2 service (behaves like pressing 'y')
        if self.use_ros2 and self.ros2_node is not None:
            desired = bool(self.ros2_node.enable_yolo_flag)
            if desired != self.enable_yolo:
                if desired and self.model is None:
                    self._load_yolo_model()
                self.enable_yolo = desired
            # sync OCR enable
            desired_ocr = bool(self.ros2_node.enable_ocr_flag)
            if desired_ocr != self.enable_ocr:
                self.enable_ocr = desired_ocr
            # sync yaw estimation enable
            desired_yaw = bool(self.ros2_node.enable_yaw_flag)
            if desired_yaw != self.enable_yaw_estimation:
                self.enable_yaw_estimation = desired_yaw

        yolo_enabled = self.enable_yolo

        if yolo_enabled and self.model is not None:
            t0 = time.time()
            try:
                results = self.model(frame, verbose=False, imgsz=self.imgsz, conf=self.confidence, classes=self.class_ids_filter, device="intel:gpu")
                for r in results:
                    for box in r.boxes:
                        x1, y1, x2, y2 = map(int, box.xyxy[0])
                        conf = float(box.conf[0])
                        cls_id = int(box.cls[0])
                        
                        if self.class_ids_filter is not None and cls_id not in self.class_ids_filter:
                            continue
                        
                        cls_name = self.model.names[cls_id] if hasattr(self.model, "names") else str(cls_id)

                        # Yaw (only for cars); include key in detection even if None
                        yaw_deg = None
                        if self.enable_yaw_estimation and str(cls_name).lower() == "car":
                            src = raw_frame if raw_frame is not None else frame
                            yaw_deg = self._estimate_yaw_from_bbox_grabcut(src, x1, y1, x2, y2)
                        det = {
                            "x1": x1,
                            "y1": y1,
                            "x2": x2,
                            "y2": y2,
                            "conf": conf,
                            "cls_id": cls_id,
                            "cls_name": cls_name,
                            "yaw_deg": yaw_deg,
                        }
                        detections.append(det)

                        # Track plate candidates for OCR (pick largest later)
                        if "plate" in str(cls_name).lower():
                            area = max(1, (x2 - x1) * (y2 - y1))
                            plate_targets.append((len(detections) - 1, (x1, y1, x2, y2), area))

                        label = f"{cls_name} {conf:.2f}"
                        if yaw_deg is not None:
                            label += f" yaw:{yaw_deg:.0f}"

                        cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
                        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
                        cv2.rectangle(frame, (x1, y1 - th - 4), (x1 + tw, y1), (0, 255, 0), -1)
                        cv2.putText(frame, label, (x1, y1 - 2), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)

                inference_ms = (time.time() - t0) * 1000.0
            except Exception as e:
                print(f"[ERROR] YOLO error: {e}")
        elif yolo_enabled and self.model is None:
            self._load_yolo_model()

        # OCR on detected plates (largest bbox only, use raw frame to avoid drawings)
        if self.enable_ocr and self.external_ocr_host and plate_targets:
            try:
                t0 = time.time()
                det_idx, (x1, y1, x2, y2), _ = max(plate_targets, key=lambda t: t[2])
                x1c, y1c = max(0, x1), max(0, y1)
                x2c, y2c = max(x1c + 1, x2), max(y1c + 1, y2)
                source_frame = raw_frame if raw_frame is not None else frame
                plate_roi = source_frame[y1c:y2c, x1c:x2c]

                bbox_tuple = (x1c, y1c, x2c, y2c)
                if self._maybe_reuse_last_ocr(bbox_tuple, detections, det_idx):
                    label = f"{self.last_ocr_text} ({self.last_ocr_conf:.2f})"
                    cv2.putText(frame, label, (x1c, max(0, y1c - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
                else:
                    if self._start_async_ocr(bbox_tuple, plate_roi, detections, det_idx):
                        cv2.putText(frame, "OCR...", (x1c, max(0, y1c - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
                ocr_ms = (time.time() - t0) * 1000.0
            except Exception as e:
                print(f"[ERROR] OCR error: {e}")

        return frame, detections, inference_ms + ocr_ms

    # --------------------------
    # Recording helpers
    # --------------------------

    def _sync_record_flag(self):
        if self.use_ros2 and self.ros2_node is not None:
            desired = bool(self.ros2_node.record_flag)
            if desired != self.record_active:
                if desired:
                    self._start_recording()
                else:
                    self._stop_recording()

    def _bbox_iou(self, b1, b2):
        if b1 is None or b2 is None:
            return 0.0
        x1 = max(b1[0], b2[0])
        y1 = max(b1[1], b2[1])
        x2 = min(b1[2], b2[2])
        y2 = min(b1[3], b2[3])
        inter_w = max(0, x2 - x1)
        inter_h = max(0, y2 - y1)
        inter = inter_w * inter_h
        if inter == 0:
            return 0.0
        area1 = (b1[2] - b1[0]) * (b1[3] - b1[1])
        area2 = (b2[2] - b2[0]) * (b2[3] - b2[1])
        union = area1 + area2 - inter
        return inter / max(union, 1e-6)

    def _maybe_reuse_last_ocr(self, bbox, detections, det_idx):
        """Reuse OCR result if bbox is effectively the same and still fresh."""
        if not self.last_ocr_text:
            return False
        if time.time() - self.last_ocr_time > self.ocr_cooldown:
            return False
        if self._bbox_iou(self.last_ocr_bbox, bbox) < self.ocr_min_iou:
            return False
        detections[det_idx]["text"] = self.last_ocr_text
        detections[det_idx]["text_conf"] = float(self.last_ocr_conf)
        return True

    def _cache_last_ocr(self, bbox, text, conf):
        self.last_ocr_bbox = bbox
        self.last_ocr_text = text
        self.last_ocr_conf = conf
        self.last_ocr_time = time.time()

    def _remote_ocr(self, roi_rgb):
        """Send ROI to external OCR server and return parsed result."""
        try:
            h, w, c = roi_rgb.shape
            roi_rgb = np.ascontiguousarray(roi_rgb, dtype=np.uint8)
            payload = base64.b64encode(roi_rgb.tobytes()).decode("ascii")
            request = json.dumps({"data_b64": payload, "shape": [int(h), int(w), int(c)]}).encode("utf-8")
            header = struct.pack(">I", len(request))

            with socket.create_connection((self.external_ocr_host, self.external_ocr_port), timeout=self.external_ocr_timeout) as s:
                s.sendall(header + request)
                resp_len_raw = self._recv_exact(s, 4)
                if not resp_len_raw:
                    return None
                resp_len = struct.unpack(">I", resp_len_raw)[0]
                resp = self._recv_exact(s, resp_len)
                if not resp:
                    return None
                data = json.loads(resp.decode("utf-8"))
                text = data.get("text")
                score = float(data.get("score", 0.0))
                time_ms = float(data.get("time_ms", 0.0))
                if text:
                    return (text, score, time_ms)
        except Exception:
            pass
        return None

    def _recv_exact(self, sock, n):
        """Receive exactly n bytes or return None."""
        chunks = []
        remaining = n
        while remaining > 0:
            try:
                chunk = sock.recv(remaining)
            except socket.timeout:
                return None
            if not chunk:
                return None
            chunks.append(chunk)
            remaining -= len(chunk)
        return b"".join(chunks)

    def _prepare_plate_for_ocr(self, roi_bgr):
        """Convert ROI to RGB and resize to a bandwidth-friendly size for OCR server."""
        roi_rgb = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2RGB)
        h, w = roi_rgb.shape[:2]
        max_side = max(h, w)
        if max_side < 320:
            scale = 320.0 / max_side
            roi_rgb = cv2.resize(roi_rgb, (int(w * scale), int(h * scale)), interpolation=cv2.INTER_CUBIC)
            h, w = roi_rgb.shape[:2]
            max_side = max(h, w)
        if max_side > 640:
            scale = 640.0 / max_side
            roi_rgb = cv2.resize(roi_rgb, (int(w * scale), int(h * scale)), interpolation=cv2.INTER_AREA)
        return roi_rgb

    def _run_ocr(self, roi):
        """Run OCR on ROI and return best (text, score) or None."""
        try:
            if roi is None or roi.size == 0:
                return None
            if roi.ndim == 2:
                roi = cv2.cvtColor(roi, cv2.COLOR_GRAY2BGR)
            if roi.shape[0] < 5 or roi.shape[1] < 5:
                return None

            roi_rgb = self._prepare_plate_for_ocr(roi)
            if self.enable_ocr and self.external_ocr_host:
                return self._remote_ocr(roi_rgb)
            return None
        except Exception:
            return None

    def _start_async_ocr(self, bbox, roi, detections, det_idx):
        """Fire-and-forget OCR call so the main loop stays responsive."""
        if self.ocr_inflight:
            return False
        if roi is None or roi.size == 0:
            return False

        roi_copy = roi.copy()
        self.ocr_inflight = True

        def worker():
            try:
                result = self._run_ocr(roi_copy)
                if result:
                    text, conf, time_ms = result
                    self._cache_last_ocr(bbox, text, conf)
                    detections[det_idx]["text"] = text
                    detections[det_idx]["text_conf"] = float(conf)
                    print(f"[OCR] text='{text}' conf={conf:.2f} e2e={time_ms:.1f}ms")
            finally:
                self.ocr_inflight = False

        threading.Thread(target=worker, daemon=True).start()
        return True

    def _start_recording(self):
        self.record_frame_count = 0
        self.record_active = True
        self.last_record_time = time.time()  # Reset zamanı
        ts = time.strftime("%Y%m%d-%H%M%S")
        print(f"[INFO] Resim kaydı başlatıldı -> {self.record_dir}/{ts}_*.jpg (0.5 saniyede bir, overlay'siz)")

    def _stop_recording(self):
        if self.record_active:
            print(f"[INFO] Resim kaydı durduruldu ({self.record_frame_count} kare kaydedildi)")
        self.record_active = False
        self.record_frame_count = 0

    def _save_frame(self, frame):
        """Yarım saniyede bir görüntü kaydet"""
        try:
            current_time = time.time()
            # Kayıt aralığı geçtiyse kaydet
            if current_time - self.last_record_time >= self.record_interval:
                ts = time.strftime("%Y%m%d-%H%M%S")
                filename = os.path.join(self.record_dir, f"frame_{ts}_{self.record_frame_count:06d}.jpg")
                cv2.imwrite(filename, frame)
                self.record_frame_count += 1
                self.last_record_time = current_time
        except Exception as e:
            print(f"[ERROR] Resim kayıt hatası: {e}")

    def draw_overlay(self, frame, inference_ms, detections_count):
        """Draw FPS and status overlay."""
        if not self.show_fps:
            return frame

        info_text = f"FPS: {self.current_fps:.1f}"
        if self.enable_yolo:
            info_text += f" | YOLO/OCR: {inference_ms:.1f}ms | Detections: {detections_count}"
        if self.record_active:
            info_text += " | REC"
        cv2.putText(frame, info_text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

        mode_bits = []
        mode_bits.append("YOLO ON" if self.enable_yolo else "YOLO OFF")
        mode_bits.append("OCR ON" if self.enable_ocr else "OCR OFF")
        mode_bits.append("YAW ON" if self.enable_yaw_estimation else "YAW OFF")
        mode_text = " | ".join(mode_bits)
        cv2.putText(frame, mode_text, (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

        cv2.putText(frame, f"Frame: {self.frame_count}", (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)

        return frame

    # --------------------------
    # Main Loop
    # --------------------------

    def _update_fps(self):
        self.frame_count += 1
        now = time.time()
        dt = now - self.last_frame_time
        if dt > 0:
            self.fps_history.append(1.0 / dt)
            self.current_fps = sum(self.fps_history) / len(self.fps_history)
        self.last_frame_time = now

    def _toggle_yolo(self):
        if not YOLO_AVAILABLE:
            print("[WARN] YOLO not available")
            return
        
        if not self.enable_yolo and self.model is None:
            if not self._load_yolo_model():
                return

        self.enable_yolo = not self.enable_yolo
        print(f"[INFO] YOLO: {'ENABLED' if self.enable_yolo else 'DISABLED'}")

    def _toggle_ocr(self):
        if not self.external_ocr_host:
            print("[WARN] External OCR host not set")
            return
        self.enable_ocr = not self.enable_ocr
        print(f"[INFO] OCR: {'ENABLED' if self.enable_ocr else 'DISABLED'}")

    def _run_file_mode(self):
        """Run on video file or webcam."""
        frame_delay = 1.0 / self.target_fps

        try:
            while self.running:
                loop_start = time.time()
                ret, frame = self.cap.read()
                if not ret:
                    print("[WARN] Failed to read frame, retrying...")
                    time.sleep(0.1)
                    continue

                # Keep a clean copy for recording (without drawings)
                original_frame = frame.copy()

                self._update_fps()
                self._sync_record_flag()
                frame, detections, inference_ms = self.process_frame(frame, raw_frame=original_frame)
                frame = self.draw_overlay(frame, inference_ms, len(detections))

                # Save clean frame without drawings
                if self.record_active:
                    self._save_frame(original_frame)

                # Publish to ROS2 if available
                if ROS2_AVAILABLE and self.ros2_node:
                    self.ros2_node.publish_detections(frame.shape, detections)

                cv2.imshow("Video Stream Detector", frame)
                key = cv2.waitKey(1) & 0xFF
                if key == ord("q"):
                    print("[INFO] Quit requested")
                    break
                elif key == ord("y"):
                    self._toggle_yolo()
                elif key == ord("o"):
                    self._toggle_ocr()
                elif key == ord("f"):
                    self.show_fps = not self.show_fps

                elapsed = time.time() - loop_start
                if elapsed < frame_delay:
                    time.sleep(frame_delay - elapsed)
        except KeyboardInterrupt:
            print("\n[INFO] Keyboard interrupt")
        finally:
            self.cleanup()

        return 0

    def _run_ros2_mode(self):
        """Run on ROS2 image topic."""
        if not rclpy.ok():
            rclpy.init()

        self.ros2_node = VideoStreamDetectorNode()

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.ros2_node.create_subscription(Image, self.source, self.ros2_node.ros2_image_callback, qos)

        print(f"[INFO] Subscribed to ROS2 topic: {self.source}")

        frame_delay = 1.0 / self.target_fps
        spin_thread = threading.Thread(target=self._ros2_spin, daemon=True)
        spin_thread.start()
        time.sleep(0.5)

        try:
            while self.running and rclpy.ok():
                loop_start = time.time()

                with self.ros2_node.frame_lock:
                    if self.ros2_node.frame_to_publish is None:
                        time.sleep(0.01)
                        continue
                    frame = self.ros2_node.frame_to_publish.copy()

                # Keep a clean copy for recording (without drawings)
                original_frame = frame.copy()

                self._update_fps()
                self._sync_record_flag()
                frame, detections, inference_ms = self.process_frame(frame, raw_frame=original_frame)
                frame = self.draw_overlay(frame, inference_ms, len(detections))

                # Save clean frame without drawings
                if self.record_active:
                    self._save_frame(original_frame)

                self.ros2_node.publish_detections(frame.shape, detections)

                cv2.imshow("Video Stream Detector", frame)
                key = cv2.waitKey(1) & 0xFF
                if key == ord("q"):
                    print("[INFO] Quit requested")
                    break
                elif key == ord("y"):
                    self._toggle_yolo()
                elif key == ord("o"):
                    self._toggle_ocr()
                elif key == ord("f"):
                    self.show_fps = not self.show_fps

                elapsed = time.time() - loop_start
                if elapsed < frame_delay:
                    time.sleep(frame_delay - elapsed)
        except KeyboardInterrupt:
            print("\n[INFO] Keyboard interrupt")
        finally:
            self.running = False
            cv2.destroyAllWindows()

        return 0

    def _ros2_spin(self):
        try:
            rclpy.spin(self.ros2_node)
        except Exception as e:
            print(f"[ERROR] ROS2 spin error: {e}")
        finally:
            if self.ros2_node:
                try:
                    self.ros2_node.destroy_node()
                except Exception:
                    pass

    def run(self):
        if not self.setup():
            return 1

        if self.use_ros2:
            return self._run_ros2_mode()
        else:
            return self._run_file_mode()

    def cleanup(self):
        if self.cap is not None:
            self.cap.release()
        cv2.destroyAllWindows()
        if self.ros2_node is not None:
            try:
                self.ros2_node.destroy_node()
            except Exception:
                pass
        print("[INFO] Cleanup done")

    def _resolve_class_ids(self):
        if not self.class_filter:
            self.class_ids_filter = None
            return

        names = self.model.names if self.model is not None else {}
        if isinstance(names, list):
            names = {i: n for i, n in enumerate(names)}

        resolved = []
        for cls in self.class_filter:
            cls = cls.strip()
            if not cls:
                continue
            if cls.isdigit():
                resolved.append(int(cls))
                continue
            match = [i for i, n in names.items() if str(n).lower() == cls.lower()]
            if match:
                resolved.extend(match)
            else:
                print(f"[WARN] Class not found, skipping: {cls}")

        self.class_ids_filter = resolved if resolved else None

    def _load_yolo_model(self):
        """Load YOLO model once and warm up the graph."""
        if self.model is not None:
            return True
        if not YOLO_AVAILABLE:
            print("[ERROR] 'ultralytics' required for YOLO")
            return False

        print(f"[INFO] Loading YOLO model with OpenVINO: {self.model_path}")
        try:
            # 1. Modeli yükle (OpenVINO formatına otomatik çevrilir veya .xml kullanılır)
            self.model = YOLO(self.model_path, task='detect')
            
            # 2. Sınıf filtrelerini çöz
            self._resolve_class_ids()
            
            # 3. İlk boş bir kare ile GPU/NPU üzerinde 'warm-up' (ısınma) yap
            # NOT: 'device' parametresi burada kritik. 
            # Dahili ekran kartı için "GPU", işlemci için "CPU", Intel NPU için "NPU" yazın.
            dummy = np.zeros((self.imgsz, self.imgsz, 3), dtype=np.uint8)
            self.model(dummy, verbose=False, device="intel:gpu") 
            
            print("[OK] YOLO ready on OpenVINO device: GPU")
            return True
        except Exception as e:
            print(f"[ERROR] YOLO load failed: {e}")
            self.model = None
            return False


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

def parse_args():
    parser = argparse.ArgumentParser(description="Video Stream Detector with YOLO")
    parser.add_argument("--enable-yolo", action="store_true", help="Enable YOLO detection")
    parser.add_argument("--enable-ocr", action="store_true", default=True, help="Enable OCR (external only)")
    parser.add_argument("--disable-ocr", action="store_false", dest="enable_ocr", help="Disable OCR")
    parser.add_argument("--source", type=str, default="/gimbal/camera/image", help="Video source (ROS2 topic / file / camera index)")
    parser.add_argument("--model", type=str, default="yolov8n.pt", help="YOLO model file")
    parser.add_argument("--fps", type=int, default=30, help="Target FPS")
    parser.add_argument("--imgsz", type=int, default=640, help="YOLO input size")
    parser.add_argument("--conf", type=float, default=0.25, help="YOLO confidence threshold")
    parser.add_argument("--classes", type=str, default="car,plate,tree", help="Comma-separated class names/IDs")
    parser.add_argument("--cars-only", action="store_true", help="Detect cars only")
    parser.add_argument("--hfov", type=float, default=114.6, help="Camera horizontal FOV (deg)")
    parser.add_argument("--vfov", type=float, default=98.8, help="Camera vertical FOV (deg)")
    parser.add_argument("--external-ocr-host", type=str, default=None, help="Use external OCR TCP server host (required)")
    parser.add_argument("--external-ocr-port", type=int, default=5555, help="External OCR TCP server port")
    parser.add_argument("--external-ocr-timeout", type=float, default=1.0, help="External OCR socket timeout (seconds)")
    return parser.parse_args()


def main():
    args = parse_args()
    detector = VideoStreamDetector(
        source=args.source,
        enable_yolo=args.enable_yolo,
        enable_ocr=args.enable_ocr,
        model_path=args.model,
        imgsz=args.imgsz,
        confidence=args.conf,
        target_fps=args.fps,
        class_filter=[c.strip() for c in args.classes.split(",") if c.strip()],
        cars_only=args.cars_only,
        horizontal_fov=args.hfov,
        vertical_fov=args.vfov,
        external_ocr_host=args.external_ocr_host,
        external_ocr_port=args.external_ocr_port,
        external_ocr_timeout=args.external_ocr_timeout,
    )
    return detector.run()


if __name__ == "__main__":
    sys.exit(main())
