#!/usr/bin/env python3
"""Capture JPG images from the ESP32-CAM into a dataset folder.

Default: 20 images, captured every 2 seconds, saved to dataset/weeds/img_0001.jpg ...
A live camera preview is shown while capturing.

Usage:
    python capture_dataset.py                       # 20 images, live feed, every 2s
    python capture_dataset.py --count 50 --interval 1
    python capture_dataset.py --manual              # press SPACE to capture each image

Press 'q' or ESC to quit at any time.
"""

from __future__ import annotations

import argparse
import os
import re
import sys
import time
from datetime import datetime

import cv2

from view_stream import mjpeg_frames

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_STREAM_URL = "http://192.168.254.112/stream"
MIN_IMAGES = 20


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Capture a JPG dataset from ESP32-CAM")
    parser.add_argument("--stream-url", default=DEFAULT_STREAM_URL, help="MJPEG endpoint for live preview")
    parser.add_argument("--out", default=os.path.join(ROOT, "dataset"), help="Dataset root folder")
    parser.add_argument("--label", default="weeds", help="Class subfolder (empty = no subfolder)")
    parser.add_argument("--count", type=int, default=MIN_IMAGES, help=f"Images to capture (min {MIN_IMAGES})")
    parser.add_argument("--interval", type=float, default=2.0, help="Seconds between captures (default: 2)")
    parser.add_argument("--preview", dest="preview", action="store_true", default=True,
                        help="Show live camera feed while capturing (default)")
    parser.add_argument("--no-preview", dest="preview", action="store_false",
                        help="Capture in the background without a window")
    parser.add_argument("--min-diff", type=float, default=0.0, help="Skip near-identical frames (0 = off)")
    parser.add_argument("--manual", action="store_true", help="Press SPACE to capture from live stream")
    parser.add_argument("--prefix", default="img", help="Filename prefix")
    parser.add_argument("--quality", type=int, default=95, help="JPEG quality 1-100")
    parser.add_argument("--flip", choices=["none", "h", "v", "both"], default="none")
    parser.add_argument("--timeout", type=float, default=10.0)
    return parser.parse_args()


def target_folder(args: argparse.Namespace) -> str:
    folder = os.path.join(args.out, args.label) if args.label else args.out
    os.makedirs(folder, exist_ok=True)
    return folder


def next_index(folder: str, prefix: str) -> int:
    """Don't overwrite files from an earlier capture run."""
    pattern = re.compile(rf"^{re.escape(prefix)}_(\d+)\.jpg$", re.IGNORECASE)
    highest = 0
    for name in os.listdir(folder):
        match = pattern.match(name)
        if match:
            highest = max(highest, int(match.group(1)))
    return highest + 1


def apply_flip(frame, flip: str):
    code = {"none": None, "h": 1, "v": 0, "both": -1}[flip]
    return frame if code is None else cv2.flip(frame, code)


def save_frame(frame, folder: str, prefix: str, index: int, quality: int) -> str:
    filename = f"{prefix}_{index:04d}.jpg"
    path = os.path.join(folder, filename)
    ok = cv2.imwrite(path, frame, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
    if not ok:
        raise OSError(f"Failed to write {path}")
    return filename


def log_line(folder: str, line: str) -> None:
    with open(os.path.join(folder, "capture_log.txt"), "a", encoding="utf-8") as log:
        log.write(line + "\n")


def timed_capture(args: argparse.Namespace, folder: str, start_index: int, count: int) -> int:
    """Show the live feed and save one frame every `interval` seconds."""
    index = start_index
    saved = 0
    last_gray = None
    last_capture = time.time() - args.interval  # capture the first frame immediately

    for frame in mjpeg_frames(args.stream_url, args.timeout):
        frame = apply_flip(frame, args.flip)

        if args.preview:
            remaining = max(0.0, args.interval - (time.time() - last_capture))
            preview = frame.copy()
            cv2.putText(
                preview,
                f"Next capture in {remaining:.1f}s | Saved {saved}/{count} | q=quit",
                (10, 26),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 255, 0),
                2,
                cv2.LINE_AA,
            )
            cv2.imshow("Dataset capture", preview)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break

        if time.time() - last_capture < args.interval:
            continue

        if args.min_diff > 0:
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            if last_gray is not None and float(cv2.absdiff(gray, last_gray).mean()) < args.min_diff:
                last_capture = time.time()
                continue
            last_gray = gray

        filename = save_frame(frame, folder, args.prefix, index, args.quality)
        stamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        print(f"[{saved + 1:02d}/{count}] {filename}  {stamp}")
        log_line(folder, f"{filename} {stamp} {args.stream_url}")
        index += 1
        saved += 1
        last_capture = time.time()
        if saved >= count:
            break

    if args.preview:
        cv2.destroyAllWindows()
    return saved


def manual_capture(args: argparse.Namespace, folder: str, start_index: int, count: int) -> int:
    print("[info] Live preview: press SPACE to save, 'q' or ESC to quit")
    index = start_index
    saved = 0
    for frame in mjpeg_frames(args.stream_url, args.timeout):
        frame = apply_flip(frame, args.flip)
        preview = frame.copy()
        cv2.putText(
            preview,
            f"Saved {saved}/{count}  SPACE=capture  q=quit",
            (10, 26),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 255, 0),
            2,
            cv2.LINE_AA,
        )
        cv2.imshow("Dataset capture", preview)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            break
        if key == 32:  # SPACE
            filename = save_frame(frame, folder, args.prefix, index, args.quality)
            stamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
            print(f"[{saved + 1:02d}/{count}] {filename}  {stamp}")
            log_line(folder, f"{filename} {stamp} {args.stream_url}")
            index += 1
            saved += 1
            if saved >= count:
                break
    cv2.destroyAllWindows()
    return saved


def main() -> None:
    args = parse_args()
    count = max(MIN_IMAGES, args.count)
    if args.count < MIN_IMAGES:
        print(f"[warn] Minimum is {MIN_IMAGES} images -- using {MIN_IMAGES}")

    folder = target_folder(args)
    index = next_index(folder, args.prefix)
    print(f"[info] Saving {count} images to: {folder}")
    print(f"[info] First file: {args.prefix}_{index:04d}.jpg")
    print(f"[info] Capture interval: {args.interval}s | Live preview: {'on' if args.preview else 'off'}")

    try:
        if args.manual:
            saved = manual_capture(args, folder, index, count)
        else:
            saved = timed_capture(args, folder, index, count)
    except KeyboardInterrupt:
        print("\n[info] Interrupted by user")
        saved = next_index(folder, args.prefix) - index
        if args.preview:
            cv2.destroyAllWindows()

    print(f"[done] {saved} image(s) saved in {folder}")


if __name__ == "__main__":
    main()
