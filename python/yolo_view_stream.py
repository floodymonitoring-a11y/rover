#!/usr/bin/env python3
"""Live ESP32-CAM stream with YOLO detections drawn on each frame.

Usage:
    python yolo_view_stream.py

Press 'q' or ESC to quit. The model defaults to ../best.pt (relative to this file)
and the stream to http://192.168.254.112/stream.
"""

from __future__ import annotations

import argparse
import os
import sys
import time
from typing import Iterator

import cv2
import torch
from ultralytics import YOLO

from view_stream import mjpeg_frames

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_MODEL = os.path.join(ROOT, "best.pt")
DEFAULT_URL = "http://192.168.254.112/stream"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="ESP32-CAM live stream + YOLO detection")
    parser.add_argument("--model", default=DEFAULT_MODEL, help="Path to .pt weights")
    parser.add_argument("--url", default=DEFAULT_URL, help="MJPEG stream URL")
    parser.add_argument("--conf", type=float, default=0.25, help="Confidence threshold")
    parser.add_argument("--imgsz", type=int, default=160, help="Inference size (default 160; lower = faster)")
    parser.add_argument("--skip", type=int, default=1, help="Run inference every Nth frame (2 = smoother)")
    parser.add_argument("--threads", type=int, default=4, help="Torch CPU threads (default 4)")
    parser.add_argument("--device", default="cpu", help="Torch device, e.g. cpu or 0")
    parser.add_argument("--flip", choices=["none", "h", "v", "both"], default="none")
    parser.add_argument("--width", type=int, default=0, help="Resize display to this width")
    parser.add_argument("--record", default="", help="Optional output .avi file")
    parser.add_argument("--fps", type=int, default=15, help="FPS for --record")
    parser.add_argument("--timeout", type=float, default=10.0)
    return parser.parse_args()


def draw_detections(frame, result, names):
    """Cheap OpenCV box drawing (much faster than result.plot() on CPU)."""
    output = frame.copy()
    for box in result.boxes:
        x1, y1, x2, y2 = (int(v) for v in box.xyxy[0].tolist())
        confidence = float(box.conf[0])
        class_id = int(box.cls[0])
        label = f"{names.get(class_id, class_id)} {confidence:.2f}"

        cv2.rectangle(output, (x1, y1), (x2, y2), (0, 255, 0), 2)
        top = max(0, y1 - 18)
        (text_width, _), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
        cv2.rectangle(output, (x1, top), (x1 + text_width, y1), (0, 255, 0), -1)
        cv2.putText(
            output, label, (x1, top + 13),
            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1, cv2.LINE_AA,
        )
    return output


def main() -> None:
    args = parse_args()
    torch.set_num_threads(args.threads)

    if not os.path.isfile(args.model):
        print(f"[error] Model not found: {args.model}", file=sys.stderr)
        sys.exit(1)

    print(f"[info] Loading model: {args.model}")
    model = YOLO(args.model)
    print(f"[info] Classes: {model.names}")
    if args.device == "cpu":
        print("[info] Using CPU. For more speed use a CUDA build of torch + --device 0")

    flip_code = {"none": None, "h": 1, "v": 0, "both": -1}[args.flip]
    writer = None
    annotated = None
    frame_no = 0
    count = 0
    measured_fps = 0.0
    window_start = time.time()

    try:
        for frame in mjpeg_frames(args.url, args.timeout):
            frame_no += 1
            if flip_code is not None:
                frame = cv2.flip(frame, flip_code)

            if args.skip <= 1 or frame_no % args.skip == 1:
                results = model.predict(
                    frame,
                    imgsz=args.imgsz,
                    conf=args.conf,
                    device=args.device,
                    verbose=False,
                )
                annotated = draw_detections(frame, results[0], model.names)

            display = annotated if annotated is not None else frame
            if args.width > 0 and display.shape[1] != args.width:
                scale = args.width / display.shape[1]
                display = cv2.resize(display, None, fx=scale, fy=scale)

            count += 1
            now = time.time()
            if now - window_start >= 1.0:
                measured_fps = count / (now - window_start)
                count = 0
                window_start = now

            if writer is None and args.record:
                height, width = display.shape[:2]
                writer = cv2.VideoWriter(
                    args.record,
                    cv2.VideoWriter_fourcc(*"MJPG"),
                    args.fps,
                    (width, height),
                )

            to_show = display.copy()
            cv2.putText(
                to_show,
                f"{measured_fps:.1f} FPS",
                (10, 26),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 255, 0),
                2,
                cv2.LINE_AA,
            )
            if writer is not None:
                writer.write(to_show)

            cv2.imshow("ESP32-CAM + YOLO", to_show)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
    except KeyboardInterrupt:
        print("\n[info] Interrupted by user")
    finally:
        if writer is not None:
            writer.release()
            print(f"[info] Saved recording to {args.record}")
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
