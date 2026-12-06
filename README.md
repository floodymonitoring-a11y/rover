# ESP32-CAM ↔ Python (WiFi MJPEG)

Live camera feed from an AI-Thinker ESP32-CAM into Python/OpenCV.

```
esp32cam_rover/
  esp32cam_rover.ino    # combined camera + rover sketch (ONE board)
esp32cam_camera/
  esp32cam_camera.ino   # camera-only sketch (if you have a separate rover board)
rover.ino               # motor controller only (separate rover board)
python/
  requirements.txt
  requirements-yolo.txt
  view_stream.py        # live window + optional recording
  snapshot.py           # single frame
  yolo_view_stream.py   # live feed + detections
  capture_dataset.py    # JPG dataset capture
  weed_tracker.py       # autonomous weed tracking
```

## 1. Wire / prepare the hardware

Most ESP32-CAM boards (AI-Thinker) need no wiring — the camera is already attached.
You just need:

- USB-TTL adapter (5V **and** 3.3V capable; many adapters can't supply enough current on 3.3V)
- Connect: `5V → 5V`, `GND → GND`, `U0R (TX) → RX`, `U0T (RX) → TX`
- **Hold IO0 to GND while powering on / resetting** to enter download mode, then release after upload starts.

## 2. Upload the sketch

1. Install the ESP32 board package in Arduino IDE (**Tools → Board → Boards Manager → esp32**).
2. Open `esp32cam_camera/esp32cam_camera.ino`.
3. Upload **both** sketches — this setup needs no external WiFi/router:

   | Board | Sketch |
   |---|---|
   | Motor ESP32 (rover) | `rover_wifi/rover_wifi.ino` |
   | ESP32-CAM (video) | `esp32cam_camera/esp32cam_camera.ino` |

   The rover creates its own WiFi network. Defaults at the top of the sketches:

   ```cpp
   const char* AP_SSID     = "SPUP-Rover";
   const char* AP_PASSWORD = "rover2026";
   ```

   Fixed addresses (no DHCP guessing):

   | Device | Address |
   |---|---|
   | Rover (access point) | `192.168.4.1` |
   | ESP32-CAM | `192.168.4.50` |
   | Laptop | `192.168.4.x` automatically |

4. Connect the **laptop** to the **`SPUP-Rover`** WiFi network (password
   `rover2026`). It gets `192.168.4.x` automatically.

5. Camera board settings:

   | Setting | Value |
   |---|---|
   | Board | ESP32 Dev Module |
   | PSRAM | Enabled (disable if your board has no PSRAM) |
   | Upload Speed | 921600 (drop to 115200 if upload fails) |
   | Partition Scheme | Default |

6. Upload, then open **Serial Monitor at 115200 baud**. You'll see:

   ```
   [wifi] access point: SPUP-Rover
   [wifi] rover IP: 192.168.4.1
   [wifi] connected to rover AP
   [wifi] connected, IP: 192.168.4.50
   [http] stream: http://192.168.4.50/stream
   ```

   You can paste `http://192.168.4.50/stream` into a browser to test before
   involving Python. To change the SSID, password, or addresses, edit the
   constants at the top of both sketches.

> If camera init fails, try the official `File → Examples → ESP32 Camera → CameraWebServer`
> example (select `CAMERA_MODEL_AI_THINKER`) to confirm the hardware. The Python scripts
> work with it too — just point them at `http://<ip>:81/stream`.

## 3. Python setup

```powershell
cd "C:\Users\User\Desktop\ICARUTECH PROJECTS\spup 2026\rover\python"
pip install -r requirements.txt
```

## 4. Run the live viewer

```powershell
python view_stream.py --url http://192.168.4.50/stream
```

Press **q** or **ESC** to quit. Optional extras:

```powershell
# Scale down the window
python view_stream.py --url http://<ip>/stream --width 640

# Record while viewing
python view_stream.py --url http://<ip>/stream --record rover.avi
```

Single snapshot:

```powershell
python snapshot.py --url http://192.168.4.50/capture --out shot.jpg
```

## 5. YOLO detection on the live feed

`../best.pt` detects the `weeds` class. Ultralytics and torch are already installed; if
setting up elsewhere, use `pip install -r requirements-yolo.txt`.

```powershell
cd "C:\Users\User\Desktop\ICARUTECH PROJECTS\spup 2026\rover\python"
python yolo_view_stream.py
```

Press **q** or **ESC** to quit. Useful options:

```powershell
python yolo_view_stream.py --conf 0.4               # stricter detections
python yolo_view_stream.py --imgsz 128              # even faster (lower accuracy)
python yolo_view_stream.py --skip 2                 # infer every 2nd frame, smoother video
python yolo_view_stream.py --flip both              # if the camera image is rotated 180°
python yolo_view_stream.py --record detections.avi  # save the annotated video
```

Speed notes: inference defaults to `--imgsz 160` with 4 CPU threads, and boxes are drawn
with OpenCV instead of `result.plot()` — together this is roughly **2.5× faster** than
the old `320`/plot setup. On this CPU: ~45 ms/frame (~22 FPS) at 160, versus ~110 ms
(~9 FPS) at 320 with plotting. For a bigger gain, install the CUDA build of torch and
pass `--device 0` if you have an NVIDIA GPU.

## 6. Capture a JPG dataset for retraining

`capture_dataset.py` creates `dataset/weeds/` and saves at least **20** JPGs from the
camera. A **live camera feed** is shown while it runs, and one frame is saved every
**2 seconds** by default. Press `q` or `ESC` to stop early. Existing files are never
overwritten — numbering continues automatically.

```powershell
cd "C:\Users\User\Desktop\ICARUTECH PROJECTS\spup 2026\rover\python"
python capture_dataset.py
```

Options:

```powershell
python capture_dataset.py --count 50 --interval 1    # 50 images, every 1s
python capture_dataset.py --no-preview               # capture without the live window
python capture_dataset.py --min-diff 5               # skip near-identical frames
python capture_dataset.py --manual                   # SPACE to capture from live view
python capture_dataset.py --label weeds --flip both  # class folder + fix rotation
```

A `capture_log.txt` is written in the folder with a timestamp for each image.
For YOLO retraining, put your images in `dataset/images/train/` and matching label
`.txt` files in `dataset/labels/train/`, then point your `data.yaml` at those folders.

## 7. One-board combined sketch: camera + rover

If you have **only one ESP32-CAM**, upload:

```
esp32cam_rover/esp32cam_rover.ino
```

instead of `esp32cam_camera.ino` and `rover.ino`. It streams video over WiFi and
accepts motor commands at `http://<ip>/cmd?c=W` while the stream is running.

| Pin | Use |
|---|---|
| GPIO 2 | ENA (right motor enable) |
| GPIO 4 | ENB (left motor enable) — same pin as the onboard flash LED |
| GPIO 12 | Sharp IR analog input |
| GPIO 13 / 14 | I2C SDA / SCL for PCF8575 |

Do not use SD-card features, which share GPIO 4/12/13/14. The flash LED feature is
removed because GPIO 4 is now a motor enable.

## 8. Autonomous weed tracking (two boards)

`weed_tracker.py` finds the largest `weed` detection and drives the **separate
WiFi rover** (`rover_wifi.ino`). The ESP32-CAM only streams video.

Behavior (center first, then forward):
- No weed visible → stop (`X`); after the first spray it turns slowly to find another
- Weed left of center → `A`, right of center → `D` (pivot turns)
- Weed inside the center band → `W` (forward) — **only after centering**
- Weed centered and **very near** → stop (`X`), then with `--spray` run:
  1. Spray MOSFET for **3 s** (`/cmd?c=P&ms=3000`)
  2. Drive **backward 1.5 s** (`S`)
  3. **Turn left 1.5 s** (`A`)
  4. Find the next weed and repeat

Every weed gets an ID. A sprayed ID is remembered and hidden from the tracker,
so the rover never sprays the same weed twice. By default it finds and sprays
each **new** weed. Add `--spray-once` if you want only one spray until restart.

### PyQt6 GUI (recommended)

Double-click **`run_tracker_gui.bat`**. It opens **full screen** in a dark neon
HUD: live camera view with corner-bracket target lock, a system-state panel with
telemetry (command, IR reading, lock state), an event log, and controls.

- **Find Weed Again** — **spins in place** (both wheels turn in opposite
  directions, command `L`) until a weed appears, then centers, approaches,
  sprays, backs up, turns left and waits again. A search is counted in
  `--scan-pulses` pulses (default 10 = one full turn) so slow inference cannot
  cut the 360 short. Press it any time to restart the search. Use
  `--scan-command R` to spin the other way, or `A`/`D` for the old one-wheel
  pivot.
- **Stop Rover** — halts the rover **only**. The camera and YOLO detection keep
  running and the video stays live. Press Find Weed Again to resume.
- **EXIT** — ends everything, stops the rover and forces the MOSFET off.

Keyboard: **Esc** exits (same as EXIT), **F11** toggles full screen. The EXIT
button is always visible in the right-hand panel, so you can leave full screen
without a keyboard.

Scan/avoid spins are sent as short timed pulses (`--spin-pulse-ms`, default
400 ms) with a gap before the next pulse, so the motion is
**rotate → stop → rotate**, not one continuous spin.

If a weed disappears while tracking, the rover **automatically re-scans** after
`--lost-grace` seconds (default 0.8 s) — no button needed. The button is only
required after a completed spray sequence or a scan that found nothing. The
grace period prevents a single YOLO dropout from restarting the scan.

On startup the GUI immediately starts the 360° scan. After each spray it goes
backward, turns left, then **waits for the Find Weed Again button** instead of
searching automatically. A search runs `--scan-pulses` spin pulses (default
**10**, i.e. one full turn), so slow YOLO inference cannot cut the scan short;
`--scan-seconds` (default 20 s) is only a safety cap. If nothing is found it
waits for the button. Requires `PyQt6` (see `python/requirements.txt`).

```powershell
cd "C:\Users\User\Desktop\ICARUTECH PROJECTS\spup 2026\rover"
.\run_tracker_gui.bat
```

### Command-line tracker

```powershell
cd "C:\Users\User\Desktop\ICARUTECH PROJECTS\spup 2026\rover\python"
python weed_tracker.py --url http://192.168.4.50/stream --base-url http://192.168.4.1
python weed_tracker.py --url http://192.168.4.50/stream --base-url http://192.168.4.1 --speed 110 --repeat 0.6
python weed_tracker.py --dry-run --url http://192.168.4.50/stream --base-url http://192.168.4.1
```

`--base-url` must be the **rover IP**, not the camera IP. `--speed` (0-255,
default 110) controls drive speed; `--repeat` (seconds, default 0.6) controls how
often an unchanged movement is re-sent. The rover drives only in **300 ms bursts**
then coasts to a stop, so it cannot build up speed into a weed. Use `--speed 90`
for gentler motion or `--speed 130` if the motors struggle. Turn speed is
separate and slightly faster (`/turn?value=150` by default); adjust it with
`/turn?value=` if turns feel too weak or too sharp.

Detection confidence defaults to `--conf 0.35`. Lower it (for example `--conf 0.20`)
if it misses real weeds; raise it (for example `--conf 0.45`) if it locks onto
the ground or leaves.

A weed is treated as "reached" (stop + spray) when it is centered and any of
these is true:

- box area ≥ `--near-area` (default **0.11** of the frame), or
- box height ≥ `--near-height` (default **0.48** of the frame), or
- the weed's **bottom edge** reaches `--near-bottom` (default **0.95** of the
  frame height).

If the weed is already at the bottom of the frame but slightly off-center, the
rover also stops (instead of turning past it). Otherwise it centers first, then
goes forward. Set `--near-bottom 1.0` to disable the bottom-edge rule.
Sequence durations are set with
`--spray-ms 3000`, `--back-ms 1500`, and `--turn-ms 1500`. Quitting the script
always forces the MOSFET OFF via `/spray?on=0`.

**Camera/sprayer offset (important):** if the camera and sprayer are not on the
same line (for example camera on the left, sprayer 2 inches to the right), the
rover must aim the **sprayer**, not the camera center. The script shifts the
yellow target band automatically:

- `--spray-offset-in 2` — lateral distance between camera and sprayer in inches.
  Flip the sign if the band ends up on the wrong side.
- `--spray-distance-cm 25` — approximate distance when spraying
- `--camera-fov-deg 65` — horizontal camera field of view
- `--aim-gain 0.5` — how much of the geometric correction to apply. `1.0` is the
  full computed offset; lower values keep the band closer to image center.

With the defaults (`2 in`, `25 cm`, `65°`, `gain 0.5`), the aim point is about
**8% left** of the image center (band center ≈ 42% of width), and the yellow
target band in the video moves with it. Watch the video: the weed must be inside
the **shifted yellow band** before it sprays. Fine-tune with an explicit
override, for example `--aim-offset 0.10` (positive = aim right, negative = aim
left). If the band is on the wrong side, use the opposite sign, e.g.
`--aim-offset -0.10`. To spread the band back out, raise `--aim-gain`.

For an in-place spin (both wheels opposite directions, no forward travel) use
`/cmd?c=L` or `/cmd?c=R`. `A`/`D` remain one-wheel pivot turns used for
steering toward a weed. Turns run a little faster than the drive speed by
default (`/turn?value=150`) so rotation is quicker without being abrupt.

### Sharp IR obstacle avoidance (GUI)

The GUI polls `/status` about 2×/second. When the Sharp IR reports `ir_blocked`
and **no weed is visible**, it assumes the reading is a wall/obstacle and
**reverses** with `--avoid-command` (default `S`) in `--avoid-ms` pulses. As
soon as the sensor clears, it **automatically starts the 360° scan again** — no
button press needed. If a weed is visible, the sensor is ignored so the rover
can still approach and spray that weed; use `--ir-always-avoid` to make the
obstacle win instead. Set `--avoid-command R` if you prefer to spin away
instead of reversing. The live `sharp_raw` value is shown in the video overlay
and status line.

Your Sharp covers roughly 20–80 cm, so tune the trigger with `--ir-threshold`
(or `/ir?threshold=`). Open `/status`, note `sharp_raw` with an object at your
decision distance, and use that value as the threshold. Most Sharp sensors read
**higher when closer**, so a lower threshold detects obstacles farther away.

The **Sharp IR on GPIO 12** stops the rover whenever it sees something closer
than the threshold (default raw `1800`, higher = closer on most Sharp sensors).
Check `/status` for `sharp_raw` and `ir_blocked`. Change it live with:

```
http://192.168.4.1/ir?threshold=1200   farther stop
http://192.168.4.1/ir?threshold=2500   closer stop
http://192.168.4.1/ir?threshold=4095   safety off
http://192.168.4.1/ir?invert=1         if your sensor reads LOW when close
```

Or set it from Python with `--ir-threshold 1800`.

For `rover.ino` over USB instead:

```powershell
python weed_tracker.py --control serial --port COM5
```

Press **q** or **ESC** — the script always sends `X` before closing.

Steering now compensates for stream/inference delay: `--predict` (default 0.25s)
extrapolates the weed's sideways motion so a turn starts before it leaves the
center band, and `--turn-hold` (default 0.6s) keeps `A`/`D` active long enough
to actually rotate. The rover firmware keeps the inside wheel stopped during a
turn, so `A`/`D` are clear pivots (forward pulses stay at 300 ms, turn pulses
are 700 ms). Turn speed is slightly higher than drive speed (`/turn?value=150`
by default). Run with `--debug` to print every detection offset if steering
still looks wrong.

**Center-first rule:** `W` is only allowed when the weed is *actually* inside
the center band. Prediction never turns an off-center weed into a "centered"
one — it only picks the turn direction. Tune with `--deadzone` (center band,
default **0.08** — narrower means stricter centering), `--near-area` (default
0.11), `--near-height` (default 0.48), `--near-bottom` (default 0.95),
`--predict` (0.25s), `--turn-hold` (0.6s), and `--min-hold` (0.25s).
`--far-area` is now unused and kept only for old scripts.
Motor direction can be flipped without re-uploading:

```
http://192.168.4.1/invert?a=1&b=0   only left inverted (current default)
http://192.168.4.1/invert?a=0&b=0   neither inverted
http://192.168.4.1/invert?a=0&b=1   only right inverted
http://192.168.4.1/invert?a=1&b=1   both inverted
```

Use `/cmd?c=W&s=140` after each change and pick the combination where both
wheels go forward. If left/right steering still feels swapped, add `--reverse-steer`.

## Troubleshooting

| Symptom | Fix |
|---|---|
| Serial Monitor shows `cam init failed` / `Camera probe failed` | In the combined sketch: Arduino `Wire` uses the legacy I2C driver, which conflicts with the camera's SCCB (new driver) on core 3.x. The combined sketch now uses software I2C for the PCF8575 — re-upload it. Also try `PSRAM: Disabled`. |
| Combined sketch still fails camera init | Make sure nothing else drives GPIO 13/14, and that the PCF8575 board has pull-ups (internal pull-ups are enabled in the sketch). |
| `cam_hal: FB-OVF` repeating | Frame buffers overflow when no client reads the stream. The combined sketch now uses `CAMERA_GRAB_LATEST` and drains frames while idle — re-upload it. |
| `frame buffer malloc failed` / `Camera config failed` | PSRAM is disabled. The ESP32-CAM needs external RAM for JPEG frame buffers: **Tools → PSRAM → Enabled**, then re-upload. |
| WiFi never connects | 2.4 GHz only — ESP32-CAM cannot use 5 GHz. Double-check SSID/password. |
| Browser shows video but Python doesn't | Make sure you're using `/stream`, not `/capture`. Update the IP. |
| Stream is choppy | Lower `--width`, set `FRAMESIZE_QVGA` / `jpeg_quality = 20` in the sketch, or move closer to the router. |
| `cv2.imshow` crashes | Install `opencv-python` (not headless) and run from a desktop session. |
| Upload fails / "Failed to connect" | Hold IO0 to GND, use a powered USB-TTL adapter, reduce upload speed. |

## Notes for a rover

- Keep the ESP32-CAM and the Python machine on the same 2.4 GHz network.
- If you later add motor control over serial, keep the camera on WiFi so the serial
  link stays free for commands.
- The flash LED is available at `http://<ip>/flash?on=1` and `/flash?on=0`.
- The image orientation is set in `setup()` with `set_hmirror` / `set_vflip`. This AI-Thinker
  module needs both set to `1`. You can also change it at runtime without re-uploading:
  `http://<ip>/flip?h=1&v=1` (or `h=0&v=0` for the driver default).
- The Python viewer can flip locally with `python view_stream.py --flip h`, `--flip v`, or
  `--flip both` if you don't want to change the camera.
