#!/usr/bin/env python3
"""Live ESP32-CAM MJPEG viewer.

Usage:
    pip install -r requirements.txt
    python view_stream.py --url http://192.168.254.112:80/stream

Press 'q' or ESC to quit. Use --record to save the feed to an AVI file.
If the image is mirrored/upside down, try --flip h, --flip v, or --flip both.
"""

from __future__ import annotations

import argparse
import sys
import time
from typing import Iterator

import cv2
import numpy as np
import requests


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Display an ESP32-CAM MJPEG stream")
    parser.add_argument(
        "--url",
        default="http://192.168.254.112/stream",
        help="Full stream URL (default: http://192.168.254.112/stream)",
    )
    parser.add_argument("--width", type=int, default=0, help="Resize to this width (0 = native)")
    parser.add_argument("--record", default="", help="Optional output .avi file")
    parser.add_argument("--fps", type=int, default=15, help="FPS for --record (default: 15)")
    parser.add_argument("--timeout", type=float, default=10.0, help="HTTP read timeout in seconds")
    parser.add_argument(
        "--flip",
        choices=["none", "h", "v", "both"],
        default="none",
        help="Flip the displayed/recorded image: h=mirror, v=upside-down, both=180°",
    )
    return parser.parse_args()


def mjpeg_frames(url: str, timeout: float) -> Iterator[np.ndarray]:
    """Yield decoded frames from a multipart/x-mixed-replace JPEG stream.

    Automatically reconnects if the camera drops the connection.
    """
    buffer = bytearray()
    soi = b"\xff\xd8"  # JPEG start of image
    eoi = b"\xff\xd9"  # JPEG end of image

    while True:
        try:
            with requests.get(url, stream=True, timeout=(5, timeout)) as response:
                response.raise_for_status()
                print(f"[ok] Streaming from {url}")
                for chunk in response.iter_content(chunk_size=4096):
                    if not chunk:
                        continue
                    buffer.extend(chunk)

                    while True:
                        start = buffer.find(soi)
                        if start < 0:
                            # Keep only the last 2 bytes (a marker could be split).
                            if len(buffer) > 4096:
                                del buffer[:-2]
                            break

                        end = buffer.find(eoi, start + 2)
                        if end < 0:
                            # Incomplete frame: avoid unbounded growth.
                            if len(buffer) > 400_000:
                                del buffer[:start]
                            break

                        jpeg = bytes(buffer[start : end + 2])
                        del buffer[: end + 2]
                        frame = cv2.imdecode(
                            np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR
                        )
                        if frame is not None:
                            yield frame
        except requests.RequestException as exc:
            print(f"[warn] {exc} -- retrying in 2s...", file=sys.stderr)
            buffer.clear()
            time.sleep(2)


def main() -> None:
    args = parse_args()
    flip_code = {"none": None, "h": 1, "v": 0, "both": -1}[args.flip]
    writer = None
    count = 0
    measured_fps = 0.0
    window_start = time.time()

    try:
        for frame in mjpeg_frames(args.url, args.timeout):
            if flip_code is not None:
                frame = cv2.flip(frame, flip_code)
            if args.width > 0 and frame.shape[1] != args.width:
                scale = args.width / frame.shape[1]
                frame = cv2.resize(frame, None, fx=scale, fy=scale)

            count += 1
            now = time.time()
            if now - window_start >= 1.0:
                measured_fps = count / (now - window_start)
                count = 0
                window_start = now

            if writer is None and args.record:
                height, width = frame.shape[:2]
                writer = cv2.VideoWriter(
                    args.record,
                    cv2.VideoWriter_fourcc(*"MJPG"),
                    args.fps,
                    (width, height),
                )
                if not writer.isOpened():
                    print(f"[warn] Could not open {args.record} for writing", file=sys.stderr)
                    writer = None

            display = frame.copy()
            cv2.putText(
                display,
                f"{measured_fps:.1f} FPS",
                (10, 26),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 255, 0),
                2,
                cv2.LINE_AA,
            )
            if writer is not None:
                writer.write(frame)

            cv2.imshow("ESP32-CAM", display)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):  # q or ESC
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
