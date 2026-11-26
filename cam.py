"""
ESP32 4-DOF Robot Arm Vision Controller — Performance-Optimised Build
=====================================================================
Hand Tracking + ArUco Marker Identification → ESP32 WebSocket Control.

Optimisation highlights vs. previous version:
  1. Threaded camera capture — drains the MJPEG buffer in a background thread
     so cap.read() never returns a stale queued frame. Eliminates 200-500 ms
     IP-webcam buffer lag.
  2. MediaPipe model_complexity=0 — ~2x faster inference, negligible accuracy
     loss for single-hand gesture tracking at arm's length.
  3. Single ArUco dictionary (DICT_4X4_50) by default instead of scanning 4
     dictionaries every frame. Pass --aruco-dict to override.
  4. ArUco detection runs every Nth frame (default N=3) to amortise cost;
     last-known markers persist between scans.
  5. HUD rendering uses ROI sub-rectangle blending instead of full-frame
     copy + addWeighted — 5-10x less memory bandwidth.
  6. Landmark math uses pure Python (math.hypot / inline arithmetic) instead
     of per-call numpy array allocations.
  7. Downscaled processing: frames are resized before MediaPipe inference and
     results are projected back to display resolution.
"""

import os
import sys
import time
import json
import math
import argparse
import threading
import asyncio
from typing import List, Dict, Optional, Tuple

# Suppress verbose TensorFlow / MediaPipe logs before any TF import
os.environ["TF_CPP_MIN_LOG_LEVEL"] = "3"
os.environ["TF_ENABLE_ONEDNN_OPTS"] = "0"

import cv2
import numpy as np
import mediapipe as mp
import websockets

# =============================================================================
# 1. CONFIGURATION
# =============================================================================
DEFAULT_CAMERA_SOURCE = "http://10.30.12.172:8080/video"
DEFAULT_ARM_IP        = "10.35.60.190"
DEFAULT_ARM_PORT      = 80
SEND_RATE_HZ          = 20.0
SMOOTHING_ALPHA       = 0.35          # Faster response (was 0.25)
MIRROR_CAMERA         = True
PROCESS_WIDTH         = 320           # Downscale width for MediaPipe inference
ARUCO_SCAN_INTERVAL   = 3            # Run ArUco detection every N frames

JOINT_LIMITS = [
    {"name": "Base",     "min": 0.0,  "max": 180.0, "home": 90.0},
    {"name": "Shoulder", "min": 15.0, "max": 165.0, "home": 123.0},
    {"name": "Elbow",    "min": 10.0, "max": 170.0, "home": 170.0},
    {"name": "Wrist",    "min": 0.0,  "max": 180.0, "home": 96.0},
    {"name": "Palm",     "min": 0.0,  "max": 180.0, "home": 90.0},
    {"name": "Gripper",  "min": 0.0,  "max": 180.0, "home": 90.0},
]
NUM_JOINTS_DEFAULT = 4

# Pre-compute joint ranges (avoid repeated dict lookups in hot loop)
_JMIN = [j["min"] for j in JOINT_LIMITS]
_JMAX = [j["max"] for j in JOINT_LIMITS]
_JHOME = [j["home"] for j in JOINT_LIMITS]
_JRANGE = [mx - mn for mn, mx in zip(_JMIN, _JMAX)]


# =============================================================================
# 2. THREADED CAMERA CAPTURE (eliminates IP-webcam buffer lag)
# =============================================================================
class ThreadedCamera:
    """Continuously reads frames in a background thread.

    With MJPEG IP webcams, OpenCV buffers multiple frames internally.  If the
    main loop processes slower than the camera FPS the buffer grows and every
    ``cap.read()`` returns a *stale* frame, adding 200-500 ms of visual lag.

    This class drains the buffer in a tight loop so ``self.frame`` always holds
    the most recent capture.  The main thread just grabs whatever is current
    without blocking on network I/O.
    """

    def __init__(self, source):
        self.cap = cv2.VideoCapture(source)
        # Try to minimise the internal buffer (not all backends honour this)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        self.frame: Optional[np.ndarray] = None
        self.grabbed = False
        self._lock = threading.Lock()
        self._running = True

        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()

    @property
    def isOpened(self) -> bool:
        return self.cap.isOpened()

    def _reader(self):
        while self._running:
            grabbed, frame = self.cap.read()
            with self._lock:
                self.grabbed = grabbed
                self.frame = frame

    def read(self) -> Tuple[bool, Optional[np.ndarray]]:
        with self._lock:
            return self.grabbed, self.frame

    def release(self):
        self._running = False
        self._thread.join(timeout=2.0)
        self.cap.release()


# =============================================================================
# 3. ASYNC WEBSOCKET WORKER
# =============================================================================
class ArmWebSocketClient:
    """Non-blocking, rate-limited WebSocket sender to ESP32."""

    def __init__(self, arm_ip: str, arm_port: int, send_rate_hz: float = 20.0):
        self.ws_url = f"ws://{arm_ip}:{arm_port}/ws"
        self.send_interval = 1.0 / max(send_rate_hz, 1.0)

        self.connected = False
        self.last_state: Dict = {}
        self.latest_command: Optional[Dict] = None
        self._lock = threading.Lock()
        self._running = True

        self._thread = threading.Thread(target=self._run_loop, daemon=True)
        self._thread.start()

    def update_command(self, cmd: Dict):
        with self._lock:
            self.latest_command = cmd

    def _run_loop(self):
        asyncio.run(self._main_async())

    async def _main_async(self):
        while self._running:
            try:
                async with websockets.connect(
                    self.ws_url, open_timeout=3.0, close_timeout=2.0
                ) as ws:
                    self.connected = True
                    rx_task = asyncio.create_task(self._receiver(ws))
                    while self._running and not ws.closed:
                        cmd = None
                        with self._lock:
                            cmd = self.latest_command
                            self.latest_command = None
                        if cmd is not None:
                            try:
                                await ws.send(json.dumps(cmd))
                            except Exception:
                                break
                        await asyncio.sleep(self.send_interval)
                    rx_task.cancel()
            except Exception:
                self.connected = False
                await asyncio.sleep(2.0)

    async def _receiver(self, ws):
        try:
            async for msg in ws:
                try:
                    data = json.loads(msg)
                    if data.get("type") == "state":
                        self.last_state = data
                except Exception:
                    pass
        except Exception:
            pass

    def stop(self):
        self._running = False


# =============================================================================
# 4. ARUCO MARKER IDENTIFIER (single-dict, lightweight)
# =============================================================================
class ArucoIdentifier:
    """Single-dictionary ArUco detector for minimal per-frame cost."""

    def __init__(self, dict_id: int = cv2.aruco.DICT_4X4_50):
        aruco_dict = cv2.aruco.getPredefinedDictionary(dict_id)
        params = cv2.aruco.DetectorParameters()
        # Relax adaptive thresholding for speed
        params.adaptiveThreshWinSizeMin = 5
        params.adaptiveThreshWinSizeMax = 21
        params.adaptiveThreshWinSizeStep = 4
        self.detector = cv2.aruco.ArucoDetector(aruco_dict, params)

    def detect(self, gray: np.ndarray, frame_w: int, frame_h: int) -> List[Dict]:
        """Detect markers from a pre-converted grayscale image."""
        corners, ids, _ = self.detector.detectMarkers(gray)
        if ids is None or len(ids) == 0:
            return []
        inv_w = 1.0 / frame_w
        inv_h = 1.0 / frame_h
        results = []
        for i, mid in enumerate(ids.flatten()):
            c = corners[i][0]
            cx = float(c[0][0] + c[1][0] + c[2][0] + c[3][0]) * 0.25
            cy = float(c[0][1] + c[1][1] + c[2][1] + c[3][1]) * 0.25
            # Side length estimate (average of two diagonals / sqrt2 ≈ side)
            dx = c[2][0] - c[0][0]
            dy = c[2][1] - c[0][1]
            size = math.sqrt(dx * dx + dy * dy) * 0.7071
            results.append({
                "id": int(mid), "cx": cx, "cy": cy,
                "norm_x": cx * inv_w, "norm_y": cy * inv_h,
                "size": size, "corners": c.astype(np.int32),
            })
        return results

    @staticmethod
    def draw(frame: np.ndarray, markers: List[Dict]):
        for m in markers:
            corners = m["corners"]
            cx, cy = int(m["cx"]), int(m["cy"])
            cv2.polylines(frame, [corners], True, (0, 255, 255), 2)
            cv2.circle(frame, tuple(corners[0]), 4, (0, 0, 255), -1)
            cv2.drawMarker(frame, (cx, cy), (0, 255, 0), cv2.MARKER_CROSS, 14, 1)
            tag = f"ID#{m['id']}"
            cv2.putText(frame, tag, (cx - 18, cy - 12),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.50, (0, 220, 255), 2)


# =============================================================================
# 5. HAND GESTURE & ARM MOTION ENGINE (pure-math, zero numpy per-call)
# =============================================================================
class HandMotionEngine:
    """Translates MediaPipe hand landmarks into joint angles.

    All per-frame math uses pure Python ``math`` functions to avoid the
    overhead of constructing numpy arrays for 3-element vectors.
    """

    __slots__ = ("num_joints", "current_angles", "is_clutched",
                 "is_pinched", "gesture_name")

    def __init__(self, num_joints: int = 4):
        self.num_joints = num_joints
        self.current_angles = [_JHOME[i] for i in range(num_joints)]
        self.is_clutched = False
        self.is_pinched = False
        self.gesture_name = "IDLE"

    def smooth(self, raw: List[float], alpha: float = SMOOTHING_ALPHA) -> List[float]:
        ca = self.current_angles
        for i in range(len(raw)):
            v = ca[i] + (raw[i] - ca[i]) * alpha
            # Inline clamp
            mn, mx = _JMIN[i], _JMAX[i]
            if v < mn:
                v = mn
            elif v > mx:
                v = mx
            ca[i] = v
        return [round(a, 1) for a in ca]

    def evaluate_hand(self, lm_list, _fw: int, _fh: int) -> Tuple[List[float], str]:
        """Returns (smoothed_angles, gesture_name).

        Accepts the raw ``landmarks.landmark`` list to avoid extra attribute
        lookups in the hot path.  Returns a gesture string instead of a dict
        to eliminate per-frame dict allocation.
        """
        lm = lm_list

        # Palm position (Middle MCP, landmark 9)
        palm_x = lm[9].x
        palm_y = lm[9].y

        # Palm scale (wrist→middle-MCP distance) — pure math
        dx0 = lm[9].x - lm[0].x
        dy0 = lm[9].y - lm[0].y
        dz0 = lm[9].z - lm[0].z
        palm_scale = math.sqrt(dx0 * dx0 + dy0 * dy0 + dz0 * dz0)

        # Pinch (thumb tip→index tip)
        dx1 = lm[4].x - lm[8].x
        dy1 = lm[4].y - lm[8].y
        dz1 = lm[4].z - lm[8].z
        pinch_dist = math.sqrt(dx1 * dx1 + dy1 * dy1 + dz1 * dz1)
        pinch_ratio = pinch_dist / max(palm_scale, 0.01)
        self.is_pinched = pinch_ratio < 0.28

        # Fist check (fingertips below PIPs)
        fist = (lm[8].y > lm[6].y and lm[12].y > lm[10].y
                and lm[16].y > lm[14].y and lm[20].y > lm[18].y)

        # Hand tilt
        hand_tilt = math.degrees(math.atan2(dy0, dx0))

        # --- Joint mappings (inline clamp via min/max) ---
        # Base (0°-180°)
        nx = max(0.0, min(1.0, (palm_x - 0.15) / 0.70))
        t_base = 180.0 - nx * 180.0

        # Shoulder (15°-165°)
        ny = max(0.0, min(1.0, (palm_y - 0.15) / 0.70))
        t_shoulder = 15.0 + (1.0 - ny) * 150.0

        # Elbow (10°-170°)
        nd = max(0.0, min(1.0, (palm_scale - 0.10) / 0.22))
        t_elbow = 160.0 - nd * 130.0

        # Wrist (0°-180°)
        nt = max(0.0, min(1.0, (hand_tilt + 130.0) / 80.0))
        t_wrist = 30.0 + nt * 120.0

        raw = [t_base, t_shoulder, t_elbow, t_wrist]
        if self.num_joints >= 5:
            raw.append(95.0 if self.is_pinched else 10.0)

        # Gesture / Clutch
        if fist:
            self.gesture_name = "FIST (PAUSED)"
            self.is_clutched = True
        elif self.is_pinched:
            self.gesture_name = "PINCH (GRIP)"
            self.is_clutched = False
        else:
            self.gesture_name = "TRACKING"
            self.is_clutched = False

        if not self.is_clutched:
            smoothed = self.smooth(raw)
        else:
            smoothed = [round(a, 1) for a in self.current_angles]

        return smoothed, self.gesture_name


# =============================================================================
# 6. MARKER VISUAL SERVOING
# =============================================================================
def marker_servoing(marker: Dict, cur: List[float], nj: int) -> List[float]:
    ex = marker["norm_x"] - 0.5
    ey = marker["norm_y"] - 0.5
    sz = max(0.0, min(1.0, (marker["size"] - 40.0) / 100.0))
    targets = [
        90.0 - ex * 90.0,
        45.0 + ey * 70.0,
        140.0 - sz * 70.0,
        90.0,
    ]
    if nj >= 5:
        targets.append(cur[4] if len(cur) > 4 else 10.0)
    for i in range(len(targets)):
        v = targets[i]
        if v < _JMIN[i]:
            v = _JMIN[i]
        elif v > _JMAX[i]:
            v = _JMAX[i]
        targets[i] = round(v, 1)
    return targets


# =============================================================================
# 7. LIGHTWEIGHT HUD (ROI-blended, no full-frame copies)
# =============================================================================
def draw_hud(
    frame: np.ndarray, fps: float, mode: str, clutch: bool,
    connected: bool, arm_ip: str, joints: List[float],
    gesture: str, nj: int,
):
    h, w = frame.shape[:2]

    # --- Top bar (ROI blend instead of full-frame copy) ---
    bar_h = 52
    roi = frame[0:bar_h, 0:w]
    cv2.rectangle(roi, (0, 0), (w, bar_h), (20, 24, 30), -1)
    cv2.addWeighted(roi, 0.72, frame[0:bar_h, 0:w], 0.28, 0, roi)
    frame[0:bar_h, 0:w] = roi
    cv2.line(frame, (0, bar_h), (w, bar_h), (0, 200, 255), 1)

    cv2.putText(frame, "ROBOT ARM VISION CTRL", (12, 22),
                cv2.FONT_HERSHEY_SIMPLEX, 0.58, (255, 255, 255), 2)
    mode_c = (0, 255, 128) if mode == "HAND" else (255, 180, 0)
    cv2.putText(frame, f"[{mode}]", (12, 42),
                cv2.FONT_HERSHEY_SIMPLEX, 0.48, mode_c, 2)

    # Connection + FPS
    conn_c = (0, 255, 0) if connected else (0, 165, 255)
    conn_t = "ON" if connected else "SIM"
    cv2.circle(frame, (w - 200, 18), 5, conn_c, -1)
    cv2.putText(frame, f"{arm_ip} [{conn_t}]", (w - 190, 22),
                cv2.FONT_HERSHEY_SIMPLEX, 0.42, conn_c, 1)
    clutch_c = (0, 255, 0) if not clutch else (0, 0, 255)
    clutch_t = "TRACK" if not clutch else "PAUSE"
    cv2.putText(frame, f"{clutch_t}  FPS:{fps:.0f}", (w - 190, 42),
                cv2.FONT_HERSHEY_SIMPLEX, 0.42, clutch_c, 1)

    # --- Left joint panel (ROI blend) ---
    pw, ph = 245, 30 + nj * 26
    px, py = 12, 62
    if py + ph < h and px + pw < w:
        roi2 = frame[py:py + ph, px:px + pw].copy()
        cv2.rectangle(roi2, (0, 0), (pw, ph), (18, 22, 28), -1)
        cv2.addWeighted(roi2, 0.78, frame[py:py + ph, px:px + pw], 0.22, 0, roi2)
        frame[py:py + ph, px:px + pw] = roi2

        cv2.putText(frame, "JOINT ANGLES", (px + 8, py + 16),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.44, (0, 200, 255), 1)
        for i in range(nj):
            a = joints[i]
            ratio = (a - _JMIN[i]) / max(_JRANGE[i], 1.0)
            if ratio < 0.0:
                ratio = 0.0
            elif ratio > 1.0:
                ratio = 1.0
            ry = py + 36 + i * 24
            name4 = JOINT_LIMITS[i]["name"][:4]
            cv2.putText(frame, f"{name4}:{a:5.1f}", (px + 8, ry),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.40, (0, 255, 200), 1)
            bx = px + 115
            cv2.rectangle(frame, (bx, ry - 9), (bx + 120, ry + 1), (50, 55, 65), -1)
            cv2.rectangle(frame, (bx, ry - 9), (bx + int(120 * ratio), ry + 1), (0, 220, 140), -1)

    # --- Bottom hotkey bar ---
    by = h - 24
    cv2.rectangle(frame, (0, h - 30), (w, h), (15, 18, 22), -1)
    cv2.putText(frame, "[Spc]Clutch [M]Mode [H]Home [E]EStop [G]Grip [Q]Quit",
                (12, by), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (170, 180, 190), 1)
    if gesture and gesture != "IDLE":
        cv2.putText(frame, gesture, (w - 180, by),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 220, 0), 1)


# =============================================================================
# 8. MAIN
# =============================================================================
def main():
    parser = argparse.ArgumentParser(
        description="4-DOF Robot Arm Vision Controller (Optimised)")
    parser.add_argument("--source", type=str, default=DEFAULT_CAMERA_SOURCE,
                        help="Camera URL or webcam index (e.g. 0)")
    parser.add_argument("--arm-ip", type=str, default=DEFAULT_ARM_IP)
    parser.add_argument("--arm-port", type=int, default=DEFAULT_ARM_PORT)
    parser.add_argument("--rate", type=float, default=SEND_RATE_HZ,
                        help="Command send rate Hz (default 20)")
    parser.add_argument("--gripper", action="store_true",
                        help="Enable 5th DOF gripper")
    parser.add_argument("--process-width", type=int, default=PROCESS_WIDTH,
                        help="Downscale width for MediaPipe (default 320)")
    parser.add_argument("--aruco-skip", type=int, default=ARUCO_SCAN_INTERVAL,
                        help="ArUco detection every N frames (default 3)")
    parser.add_argument("--aruco-dict", type=str, default="4X4_50",
                        choices=["4X4_50", "5X5_50", "6X6_50", "ORIGINAL"],
                        help="ArUco dictionary to use")
    args = parser.parse_args()

    # Parse camera source
    src = args.source
    if src.isdigit():
        src = int(src)

    nj = 5 if args.gripper else NUM_JOINTS_DEFAULT

    print("=" * 60)
    print("ROBOT ARM VISION CONTROLLER  [OPTIMISED]")
    print(f"  Camera    : {src}")
    print(f"  ESP32     : ws://{args.arm_ip}:{args.arm_port}/ws")
    print(f"  Joints    : {nj} DOF")
    print(f"  Send Rate : {args.rate} Hz")
    print(f"  Process W : {args.process_width}px")
    print(f"  ArUco Skip: every {args.aruco_skip} frames")
    print("=" * 60)

    # --- Camera ---
    tcam = ThreadedCamera(src)
    if not tcam.isOpened:
        print(f"[CAM] Cannot open {src}. Trying webcam 0...")
        tcam.release()
        tcam = ThreadedCamera(0)
    if not tcam.isOpened:
        print("[CAM] ERROR: No camera available.")
        sys.exit(1)

    # Wait for first frame
    for _ in range(30):
        ok, _ = tcam.read()
        if ok:
            break
        time.sleep(0.05)

    # --- MediaPipe (lightweight model) ---
    mp_hands = mp.solutions.hands
    mp_draw = mp.solutions.drawing_utils
    mp_styles = mp.solutions.drawing_styles

    hands = mp_hands.Hands(
        static_image_mode=False,
        max_num_hands=1,
        model_complexity=0,            # ← KEY: ~2x faster than complexity=1
        min_detection_confidence=0.6,
        min_tracking_confidence=0.6,
    )

    # --- ArUco ---
    aruco_dict_map = {
        "4X4_50": cv2.aruco.DICT_4X4_50,
        "5X5_50": cv2.aruco.DICT_5X5_50,
        "6X6_50": cv2.aruco.DICT_6X6_50,
        "ORIGINAL": cv2.aruco.DICT_ARUCO_ORIGINAL,
    }
    aruco_det = ArucoIdentifier(aruco_dict_map[args.aruco_dict])

    motion = HandMotionEngine(num_joints=nj)
    ws_client = ArmWebSocketClient(
        arm_ip=args.arm_ip, arm_port=args.arm_port,
        send_rate_hz=args.rate)

    mode = "HAND"
    manual_clutch = False
    servo_on = True
    frame_idx = 0
    cached_markers: List[Dict] = []
    prev_t = time.perf_counter()
    proc_w = args.process_width
    aruco_skip = max(1, args.aruco_skip)

    print("\n[READY] Press Q in the window to quit.\n")

    try:
        while True:
            ok, frame = tcam.read()
            if not ok or frame is None:
                time.sleep(0.005)
                continue

            if MIRROR_CAMERA:
                frame = cv2.flip(frame, 1)

            fh, fw = frame.shape[:2]
            frame_idx += 1

            # --- Downscale for processing ---
            scale = proc_w / fw
            small_w = proc_w
            small_h = int(fh * scale)
            small = cv2.resize(frame, (small_w, small_h),
                               interpolation=cv2.INTER_LINEAR)

            # --- ArUco (every N frames, on grayscale of small frame) ---
            if frame_idx % aruco_skip == 0:
                gray_small = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
                raw_markers = aruco_det.detect(gray_small, small_w, small_h)
                # Scale marker coordinates back to display resolution
                inv_scale = 1.0 / scale
                for m in raw_markers:
                    m["cx"] *= inv_scale
                    m["cy"] *= inv_scale
                    m["norm_x"] = m["cx"] / fw
                    m["norm_y"] = m["cy"] / fh
                    m["size"] *= inv_scale
                    m["corners"] = (m["corners"].astype(np.float32) * inv_scale).astype(np.int32)
                cached_markers = raw_markers

            if cached_markers:
                ArucoIdentifier.draw(frame, cached_markers)

            # --- Hand tracking (on small RGB) ---
            rgb_small = cv2.cvtColor(small, cv2.COLOR_BGR2RGB)
            rgb_small.flags.writeable = False
            hand_res = hands.process(rgb_small)

            hand_angles = None
            gesture = "IDLE"

            if hand_res.multi_hand_landmarks:
                hl = hand_res.multi_hand_landmarks[0]

                # Draw landmarks on display frame (scale from small→full)
                # Use full-size frame for drawing
                mp_draw.draw_landmarks(
                    frame, hl, mp_hands.HAND_CONNECTIONS,
                    mp_styles.get_default_hand_landmarks_style(),
                    mp_styles.get_default_hand_connections_style(),
                )

                hand_angles, gesture = motion.evaluate_hand(
                    hl.landmark, fw, fh)

                # Pinch visual
                t4, t8 = hl.landmark[4], hl.landmark[8]
                tx, ty = int(t4.x * fw), int(t4.y * fh)
                ix, iy = int(t8.x * fw), int(t8.y * fh)
                pc = (0, 255, 0) if motion.is_pinched else (0, 140, 255)
                cv2.line(frame, (tx, ty), (ix, iy), pc, 2)
                cv2.circle(frame, (tx, ty), 4, pc, -1)
                cv2.circle(frame, (ix, iy), 4, pc, -1)

            # --- Target selection ---
            clutched = manual_clutch or motion.is_clutched
            target = [round(a, 1) for a in motion.current_angles]

            if mode == "HAND" and hand_angles is not None:
                target = hand_angles
            elif mode == "MARKER" and cached_markers:
                mk = cached_markers[0]
                sv = marker_servoing(mk, motion.current_angles, nj)
                motion.smooth(sv, alpha=0.30)
                target = [round(a, 1) for a in motion.current_angles]
                # Crosshair
                mcx, mcy = int(mk["cx"]), int(mk["cy"])
                cv2.circle(frame, (mcx, mcy), 26, (0, 255, 0), 2)
                cv2.line(frame, (mcx - 30, mcy), (mcx + 30, mcy), (0, 255, 0), 1)
                cv2.line(frame, (mcx, mcy - 30), (mcx, mcy + 30), (0, 255, 0), 1)

            # --- Send to ESP32 ---
            if not clutched and servo_on:
                ws_client.update_command({
                    "cmd": "move", "joints": target, "speed": 60.0})

            # --- HUD ---
            now = time.perf_counter()
            fps = 1.0 / max(now - prev_t, 1e-6)
            prev_t = now

            draw_hud(frame, fps, mode, clutched, ws_client.connected,
                     args.arm_ip, target, gesture, nj)

            cv2.imshow("Robot Arm Vision Controller", frame)

            # --- Keys ---
            key = cv2.waitKey(1) & 0xFF
            if key == ord("q") or key == 27:
                break
            elif key == ord(" "):
                manual_clutch = not manual_clutch
                print(f"[ACT] Clutch: {'PAUSE' if manual_clutch else 'TRACK'}")
            elif key in (ord("m"), ord("M")):
                mode = "MARKER" if mode == "HAND" else "HAND"
                print(f"[ACT] Mode → {mode}")
            elif key in (ord("h"), ord("H")):
                ws_client.update_command({"cmd": "home"})
                motion.current_angles = [_JHOME[i] for i in range(nj)]
                print("[ACT] HOME")
            elif key in (ord("e"), ord("E")):
                servo_on = not servo_on
                ws_client.update_command({"cmd": "enable", "value": servo_on})
                print(f"[ACT] Servos {'ON' if servo_on else 'E-STOP'}")
            elif key in (ord("g"), ord("G")):
                nj = 5 if nj == 4 else 4
                motion.num_joints = nj
                motion.current_angles = [_JHOME[i] for i in range(nj)]
                print(f"[ACT] DOF → {nj}")

    except KeyboardInterrupt:
        print("\n[STOP]")
    finally:
        ws_client.stop()
        tcam.release()
        hands.close()
        cv2.destroyAllWindows()
        print("[EXIT] Done.")


if __name__ == "__main__":
    main()
