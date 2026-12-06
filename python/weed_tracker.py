#!/usr/bin/env python3
"""Center on the largest weed, drive to it, spray, back away, find the next.

Two-board setup (no external WiFi: the rover is its own access point):
  * Rover ESP32 is the AP at 192.168.4.1 (SSID "SPUP-Rover")
  * ESP32-CAM joins that AP at 192.168.4.50 and streams MJPEG at --url
  * Rover ESP32 accepts HTTP commands at --base-url
    /cmd?c=W|A|S|D|X   forward, left, right, reverse, stop
    /cmd?c=P&ms=3000   spray for 3 seconds, then auto-off

Behavior:
  1. Turn (A/D) until the weed is inside the center band.
  2. Only then drive forward (W) in short bursts.
  3. Stop (X) when the weed is VERY near.
  4. Spray 3 s -> reverse 1.5 s -> turn left 1.5 s.
  5. Mark that weed with an ID so it is not sprayed twice, then find another.

Examples:
    python weed_tracker.py --base-url http://192.168.4.1 --spray
    python weed_tracker.py --base-url http://192.168.4.1 --spray --spray-once
    python weed_tracker.py --dry-run                 # preview decisions only

Press 'q' or ESC to stop the rover and force the MOSFET off.
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import time

import cv2
import requests
import serial
from serial.tools import list_ports
import torch
from ultralytics import YOLO

from view_stream import mjpeg_frames

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_MODEL = os.path.join(ROOT, "best.pt")
DEFAULT_URL = "http://192.168.4.50/stream"     # ESP32-CAM on the rover AP
DEFAULT_BASE_URL = "http://192.168.4.1"        # rover ESP32 access point
DEFAULT_BAUD = 115200


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="YOLO weed tracker for the ESP32-CAM rover")
    parser.add_argument("--model", default=DEFAULT_MODEL)
    parser.add_argument("--url", default=DEFAULT_URL)
    parser.add_argument("--control", choices=["http", "serial"], default="http",
                        help="Command transport (default: http for combined sketch)")
    parser.add_argument("--base-url", default=DEFAULT_BASE_URL,
                        help="Rover ESP32 base URL for HTTP commands (not the camera)")
    parser.add_argument("--port", default="", help="Serial port for --control serial (auto-detect if empty)")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD)
    parser.add_argument("--dry-run", action="store_true", help="Preview decisions; send no commands")
    parser.add_argument("--imgsz", type=int, default=160)
    parser.add_argument("--conf", type=float, default=0.35,
                        help="YOLO confidence threshold; higher = fewer false detections (default: 0.35)")
    parser.add_argument("--threads", type=int, default=4)
    parser.add_argument("--skip", type=int, default=2, help="Infer every Nth frame")
    parser.add_argument("--device", default="cpu", help="Torch device (cpu or 0 for GPU)")
    parser.add_argument("--timeout", type=float, default=10.0, help="Stream read timeout")
    parser.add_argument("--flip", choices=["none", "h", "v", "both"], default="none")
    parser.add_argument("--deadzone", type=float, default=0.08,
                        help="Center band fraction; the weed must be inside this before W is allowed")
    parser.add_argument("--min-area", type=float, default=0.01,
                        help="Ignore weeds smaller than this fraction of the image")
    parser.add_argument("--far-area", type=float, default=0.0,
                        help="Deprecated/no-op: centering now always happens before forward")
    parser.add_argument("--near-area", type=float, default=0.10,
                        help="Stop/spray when the weed box covers this fraction of the image "
                             "(default: 0.10)")
    parser.add_argument("--near-height", type=float, default=0.45,
                        help="Also count as very near when the box is this tall a fraction "
                             "of the frame (default: 0.45)")
    parser.add_argument("--near-bottom", type=float, default=0.925,
                        help="Also count as very near when the weed's bottom edge reaches "
                             "this fraction of the frame height while centered "
                             "(default: 0.925; set 1.0 to disable)")
    parser.add_argument("--min-hold", type=float, default=0.25,
                        help="Minimum seconds a forward/stop command is held")
    parser.add_argument("--turn-hold", type=float, default=0.7,
                        help="Minimum seconds a left/right turn is held (default: 0.7)")
    parser.add_argument("--debug", action="store_true",
                        help="Print every detection offset to see why a command was chosen")
    parser.add_argument("--predict", type=float, default=0.25,
                        help="Seconds of motion to predict, compensating stream delay (default: 0.25)")
    parser.add_argument("--search", action="store_true", help="Turn slowly when no weed is visible")
    parser.add_argument("--scan-seconds", type=float, default=20.0,
                        help="GUI: safety cap in seconds while spinning for a weed "
                             "(default: 20; --scan-pulses normally ends the scan first)")
    parser.add_argument("--scan-pulses", type=int, default=10,
                        help="GUI: number of spin pulses per 360 search, so a slow "
                             "YOLO cannot cut the scan short (default: 10; 0 = time only)")
    parser.add_argument("--scan-command", choices=["L", "R", "A", "D"], default="L",
                        help="GUI: L/R spin in place with opposite wheels (default L); A/D pivot")
    parser.add_argument("--avoid-command", choices=["S", "L", "R", "A", "D"], default="S",
                        help="GUI: command when Sharp IR sees an obstacle (default S = reverse)")
    parser.add_argument("--avoid-ms", type=int, default=800,
                        help="GUI: milliseconds per reverse/spin pulse when avoiding (default 800)")
    parser.add_argument("--ir-always-avoid", action="store_true",
                        help="GUI: rotate on IR even when a weed is visible (default: weed wins)")
    parser.add_argument("--spin-pulse-ms", type=int, default=400,
                        help="GUI: each scan/avoid spin pulse in ms (default 400, then a short stop)")
    parser.add_argument("--lost-grace", type=float, default=0.8,
                        help="GUI: seconds a weed must stay missing before auto re-scan (default 0.8)")
    parser.add_argument("--spray", action="store_true",
                        help="Enable the lock/spray/back/left/find-again sequence")
    parser.add_argument("--spray-once", action="store_true",
                        help="Spray only once total (old behaviour); default sprays each NEW target")
    parser.add_argument("--spray-ms", type=int, default=3000, help="Spray duration in ms (default: 3000)")
    parser.add_argument("--back-ms", type=int, default=1500, help="Backward duration after spray (default: 1500)")
    parser.add_argument("--turn-ms", type=int, default=1500, help="Left-turn duration after backing (default: 1500)")
    parser.add_argument("--speed", type=int, default=110,
                        help="Motor speed 0-255 sent with every command (default: 110)")
    parser.add_argument("--repeat", type=float, default=0.6,
                        help="Re-send an unchanged movement command every N seconds (default: 0.6)")
    parser.add_argument("--ir-threshold", type=int, default=0,
                        help="Set Sharp IR stop threshold 0-4095 on the rover (0 = keep firmware default)")
    parser.add_argument("--aim-offset", type=float, default=None,
                        help="Where to aim in the image, as a fraction of width from center "
                             "(positive = right). Default: computed from --spray-offset-in.")
    parser.add_argument("--spray-offset-in", type=float, default=2.0,
                        help="Lateral distance from camera to sprayer in inches "
                             "(default 2.0). Flip the sign if the aim band is on the "
                             "wrong side.")
    parser.add_argument("--spray-distance-cm", type=float, default=25.0,
                        help="Approx distance to the weed when spraying, used to compute the "
                             "aim offset in cm (default 25)")
    parser.add_argument("--camera-fov-deg", type=float, default=65.0,
                        help="Camera horizontal field of view in degrees (default 65)")
    parser.add_argument("--aim-gain", type=float, default=0.5,
                        help="How much of the geometric camera/sprayer correction to apply "
                             "(default 0.5 = half correction, keeps the band closer to "
                             "image center; 1.0 = full correction)")
    parser.add_argument("--reverse-steer", action="store_true",
                        help="Reverse A/D if your image is mirrored")
    args = parser.parse_args()

    # If the camera and sprayer are side by side, the camera must look a little
    # past the weed so the sprayer lines up with it. On this rover the sprayer
    # lines up when the camera aims slightly LEFT of the weed (weed appears left
    # of image center). --aim-gain scales how far from center the band sits.
    if args.aim_offset is None:
        if args.spray_offset_in != 0 and args.spray_distance_cm > 0:
            lateral_cm = args.spray_offset_in * 2.54
            half_fov = math.radians(args.camera_fov_deg / 2.0)
            base_aim = -0.5 * (lateral_cm / args.spray_distance_cm) / math.tan(half_fov)
            args.aim_offset = base_aim * args.aim_gain
        else:
            args.aim_offset = 0.0
    args.aim_offset = max(-0.4, min(0.4, args.aim_offset))
    return args


def connect_rover(port: str, baud: int):
    """Find the rover by sending 'H' and looking for its help banner."""
    candidates = [port] if port else [p.device for p in list_ports.comports()]
    if not candidates:
        raise RuntimeError("No serial ports found. Plug in the rover or use --dry-run.")

    for candidate in candidates:
        try:
            ser = serial.Serial(candidate, baud, timeout=0.3)
            ser.dtr = False  # avoid resetting the ESP32 when opening the port
            ser.rts = False
            time.sleep(0.3)
            ser.reset_input_buffer()
            ser.write(b"H\n")
            deadline = time.time() + 2.0
            reply = b""
            while time.time() < deadline:
                if ser.in_waiting:
                    reply += ser.read(ser.in_waiting)
                    if b"ROVER CONTROL" in reply:
                        print(f"[ok] Rover found on {candidate}")
                        return ser
                time.sleep(0.05)
            ser.close()
        except serial.SerialException as exc:
            print(f"[warn] {candidate}: {exc}", file=sys.stderr)

    raise RuntimeError("No rover responded. Check port, baud, and that rover.ino is uploaded.")


def send_command(args, ser, cmd: str, ms: int = 0) -> None:
    """Send one command via HTTP or serial (no-op in dry-run)."""
    if args.dry_run:
        return
    if args.control == "http":
        url = f"{args.base_url}/cmd?c={cmd}&s={args.speed}"
        if ms > 0:
            url += f"&ms={ms}"
        try:
            requests.get(url, timeout=1.5)
        except requests.RequestException as exc:
            print(f"[warn] command {cmd} failed: {exc}", file=sys.stderr)
    elif ser is not None:
        ser.write((cmd + "\n").encode())


class OffsetPredictor:
    """Lead the steering by extrapolating the weed's sideways motion.

    The MJPEG stream and YOLO inference add latency; by the time a frame is
    processed the rover has already moved. Predicting a short distance ahead
    makes turns start before the weed leaves the center band.
    """

    def __init__(self, seconds: float):
        self.seconds = seconds
        self.previous = None
        self.previous_time = 0.0

    def reset(self) -> None:
        self.previous = None
        self.previous_time = 0.0

    def predict(self, offset: float, now: float) -> float:
        if self.seconds <= 0 or self.previous is None or self.previous_time <= 0:
            self.previous = offset
            self.previous_time = now
            return offset
        dt = now - self.previous_time
        if dt <= 0 or dt > 1.0:
            self.previous = offset
            self.previous_time = now
            return offset
        velocity = (offset - self.previous) / dt
        predicted = offset + velocity * self.seconds
        self.previous = offset
        self.previous_time = now
        return max(-0.5, min(0.5, predicted))


class TargetTracker:
    """Give each visible weed a stable ID across frames.

    A weed that has been sprayed keeps its ID forever, so the rover never
    sprays the same physical weed twice. Newly appearing weeds get new IDs.
    """

    def __init__(self, max_distance: float = 0.20, expire_after: float = 2.5,
                 spray_cooldown: float = 4.0):
        self.max_distance = max_distance
        self.expire_after = expire_after
        self.spray_cooldown = spray_cooldown
        self.targets: dict[int, dict] = {}   # id -> {cx, cy, area, last_seen}
        self.sprayed: set[int] = set()
        self.sprayed_profiles: list[dict] = []  # last position of sprayed weeds
        self.next_id = 1

    @staticmethod
    def _profile(box, width: int, height: int):
        x1, y1, x2, y2 = (int(v) for v in box.xyxy[0].tolist())
        cx = (x1 + x2) / (2.0 * width)
        cy = (y1 + y2) / (2.0 * height)
        area = max(0, x2 - x1) * max(0, y2 - y1) / float(width * height)
        return cx, cy, max(area, 1e-6)

    def _matches_sprayed_profile(self, cx, cy, area, now) -> bool:
        """Was this spot sprayed very recently? Prevents an instant re-spray."""
        for p in self.sprayed_profiles:
            if now > p["until"]:
                continue
            if (math.hypot(cx - p["cx"], cy - p["cy"]) < 0.10
                    and 0.5 <= area / p["area"] <= 2.0):
                return True
        return False

    def update(self, boxes, width: int, height: int, now: float):
        """Return [(box, target_id), ...] for the current detections."""
        matched = []
        for box in boxes:
            cx, cy, area = self._profile(box, width, height)
            best_id, best_score = None, float("inf")
            for tid, t in self.targets.items():
                dist = math.hypot(cx - t["cx"], cy - t["cy"])
                size_diff = abs(math.log(area / t["area"]))
                score = dist + 0.15 * size_diff
                if score < best_score:
                    best_score, best_id = score, tid

            if best_id is None or best_score > self.max_distance:
                # A newly appearing weed gets its own ID. If it appears where
                # a weed was just sprayed, treat it as that same weed.
                best_id = self.next_id
                self.next_id += 1
                if self._matches_sprayed_profile(cx, cy, area, now):
                    self.sprayed.add(best_id)

            self.targets[best_id] = {
                "cx": cx, "cy": cy, "area": area, "last_seen": now,
            }
            matched.append((box, best_id))

        # Expire weed records so a genuinely NEW weed can get a fresh ID.
        for tid in list(self.targets):
            t = self.targets[tid]
            if now - t["last_seen"] > self.expire_after:
                if tid in self.sprayed:
                    self.sprayed_profiles.append({
                        "cx": t["cx"], "cy": t["cy"], "area": t["area"],
                        "until": now + self.spray_cooldown,
                    })
                del self.targets[tid]
        self.sprayed_profiles = [p for p in self.sprayed_profiles if p["until"] > now]
        return matched


def choose_command(args, frame, boxes, width: int, height: int,
                   predictor: OffsetPredictor | None = None, now: float = 0.0,
                   search: bool | None = None):
    """Return (command, info) for the largest qualifying weed."""
    want_search = args.search if search is None else search
    search_cmd = getattr(args, "scan_command", "A")  # L/R spin, A/D pivot
    if not boxes:
        if predictor is not None:
            predictor.reset()
        return (search_cmd if want_search else "X"), "no weed"

    areas = []
    for box in boxes:
        x1, y1, x2, y2 = box.xyxy[0].tolist()
        areas.append((max(0, x2 - x1) * max(0, y2 - y1), box))
    area, box = max(areas, key=lambda item: item[0])
    fraction = area / float(width * height)
    if fraction < args.min_area:
        if predictor is not None:
            predictor.reset()
        return (search_cmd if want_search else "X"), f"weed too small ({fraction:.3f})"

    x1, y1, x2, y2 = (int(v) for v in box.xyxy[0].tolist())
    center_x = (x1 + x2) / 2.0
    height_fraction = max(0, y2 - y1) / float(height)
    # Bottom edge works as a distance proxy: as the rover gets close, the weed
    # moves toward the bottom of the frame (and gets clipped) before the box
    # ever grows enough to pass --near-area / --near-height.
    bottom_fraction = min(1.0, max(0.0, y2) / float(height))
    raw_offset = center_x / width - 0.5  # -0.5 (far left) .. +0.5 (far right)
    # Shift the target so the SPRAYER lines up, not the camera center. With the
    # sprayer to the right of the camera (positive aim), the weed should sit to
    # the right of the image center.
    aim = getattr(args, "aim_offset", 0.0) or 0.0
    aimed_offset = raw_offset - aim
    predicted = predictor.predict(aimed_offset, now) if predictor is not None else aimed_offset

    # CENTER FIRST. Forward is only allowed when the weed is actually inside
    # the center band right now. Prediction is used only to pick the turn
    # direction, never to pretend an off-center weed is already centered.
    centered_now = abs(aimed_offset) < args.deadzone

    near_bottom = getattr(args, "near_bottom", 1.0) or 1.0
    near_by_size = fraction >= args.near_area or height_fraction >= args.near_height
    near_by_bottom = bottom_fraction >= near_bottom
    # Stop when centered and close. Also stop when the weed is already at the
    # bottom of the frame (very close) even if slightly off-center — otherwise
    # the rover keeps turning/driving and overshoots.
    close_enough = centered_now and (near_by_size or near_by_bottom)
    very_close = near_by_bottom and abs(aimed_offset) < max(args.deadzone * 2.0, 0.16)
    if close_enough or very_close:
        return "X", (f"target reached (area={fraction:.3f}, h={height_fraction:.2f}, "
                     f"bottom={bottom_fraction:.2f})")

    if not centered_now:
        if predicted < -args.deadzone:
            side = "left"
        elif predicted > args.deadzone:
            side = "right"
        else:
            side = "left" if aimed_offset < 0 else "right"
        cmd = ("D" if side == "left" else "A") if args.reverse_steer else \
              ("A" if side == "left" else "D")
        lead = "" if abs(predicted - aimed_offset) < 0.01 else f" pred={predicted:+.2f}"
        return cmd, f"{side} offset={aimed_offset:+.2f} aim={aim:+.2f}{lead} area={fraction:.3f}"

    # Centered but not close enough yet -> go forward.
    return "W", f"aimed offset={aimed_offset:+.2f} aim={aim:+.2f} area={fraction:.3f}"


def _corner_brackets(img, x1, y1, x2, y2, color, length, thickness=2):
    """Draw neon HUD corner brackets around a rectangle."""
    length = max(6, length)
    for (x, y, dx, dy) in (
        (x1, y1, 1, 1),
        (x2, y1, -1, 1),
        (x1, y2, 1, -1),
        (x2, y2, -1, -1),
    ):
        cv2.line(img, (x, y), (x + dx * length, y), color, thickness, cv2.LINE_AA)
        cv2.line(img, (x, y), (x, y + dy * length), color, thickness, cv2.LINE_AA)


def draw_overlay(frame, cmd: str, info: str, deadzone: float, target=None,
                 aim: float = 0.0, near_bottom: float = 0.0):
    height, width = frame.shape[:2]
    output = frame.copy()

    amber = (0, 200, 255)      # neon targeting gate (BGR)
    magenta = (255, 64, 255)   # aim axis
    green = (156, 255, 56)     # target lock
    cyan = (255, 229, 0)       # HUD text
    white = (240, 248, 250)

    center = int(width * (0.5 + aim))
    left = int(width * (0.5 + aim - deadzone))
    right = int(width * (0.5 + aim + deadzone))
    y_top = 1
    y_bot = height - 2

    # Targeting corridor + aim axis.
    cv2.line(output, (left, y_top), (left, y_bot), amber, 1, cv2.LINE_AA)
    cv2.line(output, (right, y_top), (right, y_bot), amber, 1, cv2.LINE_AA)
    cv2.line(output, (left, y_top), (right, y_top), amber, 2, cv2.LINE_AA)
    cv2.line(output, (left, y_bot), (right, y_bot), amber, 2, cv2.LINE_AA)
    cv2.line(output, (center, y_top), (center, y_bot), magenta, 1, cv2.LINE_AA)

    # Aim reticle at mid-screen.
    cy = height // 2
    cv2.circle(output, (center, cy), 9, magenta, 1, cv2.LINE_AA)
    cv2.line(output, (center - 17, cy), (center + 17, cy), magenta, 1, cv2.LINE_AA)
    cv2.line(output, (center, cy - 17), (center, cy + 17), magenta, 1, cv2.LINE_AA)

    # Close line: when the weed's bottom edge crosses this while centered,
    # the rover stops and sprays.
    if 0.0 < near_bottom < 1.0:
        y_close = int(height * near_bottom)
        cv2.line(output, (left, y_close), (right, y_close), amber, 1, cv2.LINE_AA)
        cv2.putText(output, "CLOSE", (left + 4, y_close - 4),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, amber, 1, cv2.LINE_AA)

    if target is not None:
        x1, y1, x2, y2 = target
        bracket = max(14, min(x2 - x1, y2 - y1) // 5)
        _corner_brackets(output, x1, y1, x2, y2, green, bracket, 2)
        cx = (x1 + x2) // 2
        cy = (y1 + y2) // 2
        cv2.circle(output, (cx, cy), 4, green, -1, cv2.LINE_AA)
        cv2.putText(output, "LOCK", (x1, max(14, y1 - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, green, 1, cv2.LINE_AA)

    # Translucent status bar across the top.
    bar = output.copy()
    cv2.rectangle(bar, (0, 0), (width, 42), (2, 8, 14), -1)
    cv2.addWeighted(bar, 0.58, output, 0.42, 0, output)
    cv2.putText(output, f"CMD {cmd}", (12, 27), cv2.FONT_HERSHEY_SIMPLEX,
                0.62, cyan, 2, cv2.LINE_AA)
    cv2.putText(output, info[:96], (118, 27), cv2.FONT_HERSHEY_SIMPLEX,
                0.5, white, 1, cv2.LINE_AA)

    cv2.putText(output, "Q = STOP & QUIT", (12, height - 14),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, cyan, 1, cv2.LINE_AA)
    return output


def main() -> None:
    args = parse_args()
    torch.set_num_threads(args.threads)

    if not os.path.isfile(args.model):
        print(f"[error] Model not found: {args.model}", file=sys.stderr)
        sys.exit(1)

    ser = None
    if args.control == "serial" and not args.dry_run:
        try:
            ser = connect_rover(args.port, args.baud)
        except RuntimeError as exc:
            print(f"[error] {exc}", file=sys.stderr)
            sys.exit(1)
    elif args.control == "http" and not args.dry_run:
        print(f"[info] HTTP command control: {args.base_url}/cmd?c=W")
        if args.ir_threshold > 0:
            try:
                requests.get(f"{args.base_url}/ir?threshold={args.ir_threshold}",
                             timeout=1.5)
                print(f"[info] Sharp IR threshold set to {args.ir_threshold}")
            except requests.RequestException as exc:
                print(f"[warn] could not set IR threshold: {exc}", file=sys.stderr)

    print(f"[info] Loading {args.model}")
    model = YOLO(args.model)
    print(f"[info] Classes: {model.names}")
    print(f"[info] Stream: {args.url}")

    flip_code = {"none": None, "h": 1, "v": 0, "both": -1}[args.flip]
    predictor = OffsetPredictor(args.predict)
    last_command = None
    last_change = 0.0
    last_send = 0.0

    # Target IDs stop a sprayed weed from ever being sprayed again.
    tracker = TargetTracker()
    spray_used = False
    find_again = False
    target_id = 0
    active_target_id = None
    sequence = []          # [(command, milliseconds, label), ...]
    sequence_index = 0
    sequence_end = 0.0

    frame_no = 0
    latest_boxes = []
    latest_target = None
    info = "starting"

    try:
        for frame in mjpeg_frames(args.url, args.timeout):
            frame_no += 1
            if flip_code is not None:
                frame = cv2.flip(frame, flip_code)
            height, width = frame.shape[:2]
            now_frame = time.time()

            # Advance the lock -> spray -> back -> turn-left sequence.
            if sequence:
                if now_frame >= sequence_end:
                    sequence_index += 1
                    if sequence_index >= len(sequence):
                        sequence = []
                        find_again = True
                        print("[seq] finished, finding next weed")
                    else:
                        step_cmd, step_ms, label = sequence[sequence_index]
                        send_command(args, ser, step_cmd, step_ms)
                        last_command = step_cmd
                        last_send = now_frame
                        sequence_end = now_frame + step_ms / 1000.0
                        print(f"[seq] {label}: {step_cmd} for {step_ms} ms")

            if args.skip <= 1 or frame_no % args.skip == 1:
                results = model.predict(frame, imgsz=args.imgsz, conf=args.conf,
                                        device=args.device, verbose=False)
                latest_boxes = results[0].boxes
                now = now_frame

                # Assign IDs, then hide weeds that have already been sprayed.
                matched = tracker.update(latest_boxes, width, height, now) if latest_boxes else []
                active = [(b, tid) for b, tid in matched if tid not in tracker.sprayed]
                active_boxes = [b for b, _ in active]

                cmd, info = choose_command(args, frame, active_boxes, width, height,
                                           predictor, now, search=find_again)
                if args.debug:
                    print(f"[dbg] {cmd}  {info}")

                latest_target = None
                largest_id = None
                if active:
                    largest_box, largest_id = max(
                        active,
                        key=lambda item: max(0, item[0].xyxy[0][2] - item[0].xyxy[0][0])
                                         * max(0, item[0].xyxy[0][3] - item[0].xyxy[0][1]),
                    )
                    latest_target = tuple(int(v) for v in largest_box.xyxy[0].tolist())

                if not sequence:
                    required_hold = args.turn_hold if cmd in ("A", "D") else args.min_hold
                    if cmd != last_command and (now - last_change >= required_hold or cmd == "X"):
                        send_command(args, ser, cmd)
                        last_command = cmd
                        last_change = now
                        last_send = now
                        print(f"[cmd] {cmd}  {info}")
                    elif cmd != "X" and cmd == last_command and now - last_send >= args.repeat:
                        # Keep slow movement going without flooding the rover.
                        send_command(args, ser, cmd)
                        last_send = now

                    # YOLO decides when to spray: `target reached` is set by
                    # choose_command() from the box size/height, no IR check.
                    if (args.spray and cmd == "X" and info.startswith("target reached")
                            and largest_id is not None
                            and not (args.spray_once and spray_used)):
                        tracker.sprayed.add(largest_id)
                        spray_used = True
                        active_target_id = largest_id
                        target_id += 1
                        find_again = False
                        sequence = [
                            ("P", args.spray_ms, f"spray target #{target_id}"),
                            ("S", args.back_ms, "back away"),
                            ("A", args.turn_ms, "turn left"),
                        ]
                        sequence_index = 0
                        send_command(args, ser, "P", args.spray_ms)
                        last_command = "P"
                        last_change = now
                        last_send = now
                        sequence_end = now + args.spray_ms / 1000.0
                        print(f"[seq] target #{target_id} (weed id={largest_id}) "
                              f"locked: spraying {args.spray_ms} ms")

            cv2.imshow("Weed tracker", draw_overlay(frame, last_command or "X", info,
                                                    args.deadzone, latest_target,
                                                    args.aim_offset, args.near_bottom))
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
    except KeyboardInterrupt:
        print("\n[info] Interrupted")
    finally:
        send_command(args, ser, "X")
        if args.control == "http" and not args.dry_run:
            try:
                requests.get(f"{args.base_url}/spray?on=0", timeout=1.5)
            except requests.RequestException:
                pass
        if ser is not None:
            ser.close()
        print("[cmd] X  rover stopped, MOSFET forced OFF")
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
