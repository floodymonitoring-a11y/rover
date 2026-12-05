#!/usr/bin/env python3
"""Grab a single JPEG from the ESP32-CAM.

Usage:
    python snapshot.py --url http://192.168.254.112/capture --out shot.jpg
"""

from __future__ import annotations

import argparse
import sys

import cv2
import numpy as np
import requests


def main() -> None:
    parser = argparse.ArgumentParser(description="Save one frame from an ESP32-CAM")
    parser.add_argument("--url", default="http://192.168.254.112/capture")
    parser.add_argument("--out", default="snapshot.jpg")
    args = parser.parse_args()

    response = requests.get(args.url, timeout=10)
    response.raise_for_status()
    image = cv2.imdecode(np.frombuffer(response.content, dtype=np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        print("[error] Response was not a valid JPEG. Check the URL.", file=sys.stderr)
        sys.exit(1)

    cv2.imwrite(args.out, image)
    print(f"[ok] Saved {args.out} ({image.shape[1]}x{image.shape[0]})")


if __name__ == "__main__":
    main()
