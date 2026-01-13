#!/usr/bin/env python3
import argparse
import base64
import json
import queue
import re
import socket
import struct
import threading
import time

import cv2
import numpy as np
from paddleocr import PaddleOCR

# PaddleOCR init
ocr = PaddleOCR(
    enable_hpi=True,
    use_doc_orientation_classify=False,
    use_doc_unwarping=False,
    use_textline_orientation=False,
    text_detection_model_name="PP-OCRv5_mobile_det",
    text_recognition_model_name="PP-OCRv5_mobile_rec",
    ocr_version="PP-OCRv5",
    lang="en",
)

ocr_queue = queue.Queue(maxsize=32)
_clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))

# Plaka regex patterns (Türkiye için + OCR errors)
PLATE_PATTERNS = [
    r'^[0-9]{2}[A-Z]{1,3}[0-9]{2,4}$',  # Çeşitli format: 2 digit + 1-3 harf + 3-4 digit
]

def validate_plate(text):
    """Validate plate text against patterns. Returns cleaned text or None."""
    if not text:
        return None
    
    # Clean: remove spaces, convert to uppercase
    text = text.strip().upper().replace(' ', '')
    
    # Try each pattern
    for pattern in PLATE_PATTERNS:
        if re.match(pattern, text):
            return text
    
    return None


def pick_best_rec_text(results):
    """Extract highest scoring rec_text from results."""
    best_text = None
    best_score = 0.0
    
    for res in results:
        if isinstance(res, dict):
            texts = res.get("rec_texts") or []
            scores = res.get("rec_scores") or []
        else:
            ocr_res = getattr(res, "ocr_res", None) or res
            texts = ocr_res.get("rec_texts") or []
            scores = ocr_res.get("rec_scores") or []
        
        for txt, sc in zip(texts, scores):
            if txt:
                score_f = float(sc)
                if best_text is None or score_f > best_score:
                    best_text = txt
                    best_score = score_f
    
    return best_text, best_score


def recv_exact(sock: socket.socket, n: int) -> bytes:
    """Receive exactly n bytes from socket."""
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError()
        buf.extend(chunk)
    return bytes(buf)


def decode_payload(payload: bytes, assume_rgb: bool) -> np.ndarray:
    """Decode JSON payload to numpy array."""
    obj = json.loads(payload.decode("utf-8"))
    shape = obj["shape"]
    h, w, c = shape
    
    raw = base64.b64decode(obj["data_b64"])
    img = np.frombuffer(raw, dtype=np.uint8).reshape((h, w, c))
    
    if assume_rgb and c >= 3:
        img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    
    return img



def client_reader(conn: socket.socket, assume_rgb: bool):
    """Read frames from socket and queue for OCR."""
    client_queue = queue.Queue()  # Response queue for this client
    
    def send_results():
        """Send OCR results back to client."""
        while True:
            text, score, e2e_ms = client_queue.get()
            if text is None:
                break
            try:
                resp = json.dumps({"text": text, "score": float(score), "time_ms": float(e2e_ms)}).encode("utf-8")
                conn.sendall(struct.pack(">I", len(resp)) + resp)
            except:
                break
    
    # Start response sender thread
    sender = threading.Thread(target=send_results, daemon=True)
    sender.start()
    
    try:
        conn.settimeout(5.0)
        while True:
            t_start = time.time()  # Start of full pipeline
            
            hdr = conn.recv(4)
            if not hdr:
                return
            
            if len(hdr) < 4:
                hdr = hdr + recv_exact(conn, 4 - len(hdr))
            
            msg_len = struct.unpack(">I", hdr)[0]
            if msg_len <= 0 or msg_len > 200_000_000:
                return
            
            payload = recv_exact(conn, msg_len)
            img = decode_payload(payload, assume_rgb)
            
            # Queue for OCR (non-blocking if queue full)
            try:
                ocr_queue.put_nowait((img, client_queue, t_start))
            except queue.Full:
                pass  # Drop frame if queue is full
    finally:
        client_queue.put((None, None, None))  # Signal sender to stop
        conn.close()

def _enhance_plate(gray: np.ndarray) -> np.ndarray:

    if gray is None or gray.size == 0:
        return gray

    h, w = gray.shape
    if h < 60:
        scale_factor = 2.0
        gray = cv2.resize(gray, None, fx=scale_factor, fy=scale_factor, interpolation=cv2.INTER_CUBIC)


    blurred = cv2.GaussianBlur(gray, (5, 5), 0)

    clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(12, 12))
    enhanced = clahe.apply(blurred)


    gaussian_blur_for_sharp = cv2.GaussianBlur(enhanced, (0, 0), 3.0)
    sharp = cv2.addWeighted(enhanced, 1.5, gaussian_blur_for_sharp, -0.5, 0)

    return cv2.copyMakeBorder(sharp, 5, 5, 5, 5, cv2.BORDER_REPLICATE)



def ocr_worker(enable_preview=False):
    """Process OCR queue in single thread."""
    if enable_preview:
        cv2.namedWindow("OCR Preview", cv2.WINDOW_NORMAL)
        cv2.resizeWindow("OCR Preview", 640, 480)
    
    while True:
        img, client_queue, t_start = ocr_queue.get()
        if img is None:
            break
        
        try:
            t0 = time.time()
            
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            gray = _enhance_plate(gray)
            gray3 = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
            result = ocr.predict(input=img)
            
            t1 = time.time()
            ocr_ms = (t1 - t0) * 1000
            
            best_text, best_score = pick_best_rec_text(result)
            
            finded_text = best_text 

            # Validate plate
            if best_text:
                validated = validate_plate(best_text)
                if validated:
                    best_text = validated
                else:
                    best_text = None
                    best_score = 0.0
            
            # Calculate end-to-end time from frame received to now
            t_end = time.time()
            e2e_ms = (t_end - t_start) * 1000
            
            print(f"Plate:{best_text} Score:{best_score:.2f} ocr={ocr_ms:.1f}ms e2e={e2e_ms:.1f}ms")
            
            # Show preview
            if enable_preview:
                disp = img.copy()
                label = f"{best_text} ({best_score:.2f}) e2e={e2e_ms:.0f}ms" if best_text else "No plate detected"
                cv2.putText(disp, label, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
                cv2.imshow("OCR Preview", disp)
                cv2.waitKey(1)
            
            # Send result to client
            client_queue.put((best_text, best_score, e2e_ms))
        except:
            if enable_preview:
                cv2.waitKey(1)
            e2e_ms = (time.time() - t_start) * 1000
            client_queue.put((None, 0.0, e2e_ms))
    
    if enable_preview:
        cv2.destroyAllWindows()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=5555)
    ap.add_argument("--assume-rgb", action="store_true")
    ap.add_argument("--enable-preview", action="store_true", help="Show live preview of OCR processing")
    args = ap.parse_args()
    
    # Start OCR worker thread
    ocr_thread = threading.Thread(target=ocr_worker, args=(args.enable_preview,), daemon=False)
    ocr_thread.start()
    
    # Start server
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((args.host, args.port))
    srv.listen(64)
    print(f"Listening on {args.host}:{args.port}")
    
    try:
        while True:
            conn, addr = srv.accept()
            t = threading.Thread(target=client_reader, args=(conn, args.assume_rgb), daemon=True)
            t.start()
    except KeyboardInterrupt:
        pass
    finally:
        srv.close()


if __name__ == "__main__":
    main()
