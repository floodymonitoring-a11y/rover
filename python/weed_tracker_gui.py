#!/usr/bin/env python3
"""PyQt6 GUI controller for the two-board weed rover.

Flow:
  1. On start, spin left until a weed appears (up to --scan-seconds).
  2. Center the weed, then drive forward in short bursts.
  3. Stop when VERY near, spray 3 s, back up 1.5 s, turn left 1.5 s.
  4. Stop and wait for the "Find Weed Again" button to scan again.

The window opens full screen in a futuristic HUD layout. Press EXIT (or Esc)
to stop the rover and force the MOSFET off. F11 toggles full screen.
"""

from __future__ import annotations

import os
import re
import sys
import time

import cv2
from PyQt6 import QtCore, QtGui, QtWidgets

import weed_tracker as wt

STATE_SCAN = "SCANNING 360"
STATE_TRACK = "TRACKING"
STATE_SEQ = "SPRAY SEQUENCE"
STATE_WAIT = "WAITING FOR BUTTON"
STATE_AVOID = "AVOIDING OBSTACLE"


class TrackerWorker(QtCore.QThread):
    """MJPEG reading, YOLO inference, and rover control live off the GUI thread."""

    image_ready = QtCore.pyqtSignal(object)
    status_ready = QtCore.pyqtSignal(str)
    log_ready = QtCore.pyqtSignal(str)

    def __init__(self, args, parent=None):
        super().__init__(parent)
        self.args = args
        self._running = True
        self._paused = False          # Stop Rover pauses movement, not the camera
        self._find_requested = True   # start with the 360 search

    @QtCore.pyqtSlot()
    def request_find(self):
        self._paused = False
        self._find_requested = True
        self.log_ready.emit("[gui] Find Weed Again pressed")

    @QtCore.pyqtSlot()
    def pause_rover(self):
        """Stop the rover but keep reading the camera and running detection."""
        self._paused = True
        self._send("X")
        self._status("ROVER STOPPED",
                     "camera + detection still running; press Find Weed Again")
        self.log_ready.emit("[gui] rover paused (camera still running)")

    @QtCore.pyqtSlot()
    def stop(self):
        self._running = False
        self.log_ready.emit("[gui] quit requested")

    def _send(self, cmd: str, ms: int = 0) -> None:
        if self._paused and cmd != "X":
            return  # Stop Rover blocks movement but never stops detection
        wt.send_command(self.args, None, cmd, ms)
        suffix = f" for {ms} ms" if ms else ""
        self.log_ready.emit(f"[cmd] {cmd}{suffix}")

    def _status(self, state: str, info: str = "") -> None:
        self.status_ready.emit(f"{state}  |  {info}" if info else state)

    @staticmethod
    def _largest(active):
        return max(
            active,
            key=lambda item: max(0, item[0].xyxy[0][2] - item[0].xyxy[0][0])
                             * max(0, item[0].xyxy[0][3] - item[0].xyxy[0][1]),
        )

    @staticmethod
    def _to_qimage(frame):
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        h, w, channels = rgb.shape
        return QtGui.QImage(rgb.data, w, h, channels * w,
                            QtGui.QImage.Format.Format_RGB888).copy()

    def run(self) -> None:
        args = self.args
        try:
            wt.torch.set_num_threads(args.threads)
            model = wt.YOLO(args.model)
            self.log_ready.emit(f"[info] model loaded: {args.model}")

            if (args.control == "http" and not args.dry_run and args.ir_threshold > 0):
                try:
                    wt.requests.get(f"{args.base_url}/ir?threshold={args.ir_threshold}",
                                    timeout=1.5)
                    self.log_ready.emit(f"[info] Sharp IR threshold set to {args.ir_threshold}")
                except Exception:
                    self.log_ready.emit("[warn] could not set Sharp IR threshold")

            flip_code = {"none": None, "h": 1, "v": 0, "both": -1}[args.flip]
            predictor = wt.OffsetPredictor(args.predict)
            tracker = wt.TargetTracker()

            state = STATE_SCAN
            scan_start = time.time()
            scan_pulses = 0
            sequence = []
            sequence_index = 0
            sequence_end = 0.0

            last_command = None
            last_change = 0.0
            last_send = 0.0
            spray_used = False
            lost_since = None   # when the tracked weed first disappeared
            frame_no = 0
            info = "starting"
            latest_target = None

            # Sharp IR obstacle check (polled from the rover's /status).
            ir_blocked = False
            sharp_raw = -1
            next_ir_poll = 0.0

            for frame in wt.mjpeg_frames(args.url, args.timeout):
                if not self._running:
                    break
                frame_no += 1
                if flip_code is not None:
                    frame = cv2.flip(frame, flip_code)
                height, width = frame.shape[:2]
                now = time.time()

                if (args.control == "http" and not args.dry_run and now >= next_ir_poll):
                    next_ir_poll = now + 0.4
                    try:
                        status = wt.requests.get(f"{args.base_url}/status",
                                                 timeout=0.5).json()
                        ir_blocked = bool(status.get("ir_blocked", False))
                        sharp_raw = status.get("sharp_raw", -1)
                    except Exception:
                        pass  # keep the last known value if a poll fails

                # GUI button restarts the 360 search at any time.
                if self._find_requested:
                    self._find_requested = False
                    state = STATE_SCAN
                    scan_start = now
                    scan_pulses = 0
                    sequence = []
                    last_command = None
                    last_send = now
                    last_change = now
                    lost_since = None
                    self._send("X")
                    self._status(STATE_SCAN, "rotating until a weed appears")

                # Advance spray -> back -> left, then wait for the button.
                if state == STATE_SEQ and sequence and now >= sequence_end:
                    sequence_index += 1
                    if sequence_index >= len(sequence):
                        sequence = []
                        state = STATE_WAIT
                        self._send("X")
                        self._status(STATE_WAIT, "done - press Find Weed Again")
                    else:
                        step_cmd, step_ms, label = sequence[sequence_index]
                        self._send(step_cmd, step_ms)
                        last_command = step_cmd
                        last_send = now
                        sequence_end = now + step_ms / 1000.0
                        self._status(STATE_SEQ, label)

                if args.skip <= 1 or frame_no % args.skip == 1:
                    results = model.predict(frame, imgsz=args.imgsz, conf=args.conf,
                                            device=args.device, verbose=False)
                    boxes = results[0].boxes

                    matched = tracker.update(boxes, width, height, now) if boxes else []
                    active = [(b, tid) for b, tid in matched if tid not in tracker.sprayed]
                    active_boxes = [b for b, _ in active]

                    cmd, cmd_info = wt.choose_command(args, frame, active_boxes,
                                                      width, height, predictor, now,
                                                      search=False)

                    latest_target = None
                    if active:
                        largest_box, _ = self._largest(active)
                        latest_target = tuple(int(v) for v in largest_box.xyxy[0].tolist())

                    # Sharp IR: when no weed is visible, anything the sensor
                    # sees is an obstacle -> spin away instead of hitting it.
                    obstacle = ir_blocked and (args.ir_always_avoid or not active_boxes)
                    if state == STATE_AVOID:
                        if not obstacle:
                            state = STATE_SCAN
                            scan_start = now
                            scan_pulses = 0
                            last_command = None
                            self._send("X")
                            self._status(STATE_SCAN, "obstacle cleared, scanning")
                        elif now - last_send >= args.repeat:
                            self._send(args.avoid_command, args.avoid_ms)
                            last_send = now
                            action = ("reversing" if args.avoid_command == "S"
                                      else "rotating")
                            self._status(STATE_AVOID,
                                         f"{action} away, sharp raw={sharp_raw}")
                    elif obstacle and state != STATE_SEQ:
                        state = STATE_AVOID
                        last_send = now - args.repeat  # reverse on the next frame
                        self._send("X")
                        self._status(STATE_AVOID,
                                     f"obstacle detected, sharp raw={sharp_raw}")

                    if state == STATE_SCAN:
                        # Count pulses instead of relying only on time: slow
                        # inference would otherwise expire the timer after only
                        # a few pulses, so the 360 search ends early.
                        pulse_goal = max(0, args.scan_pulses)
                        pulse_done = pulse_goal > 0 and scan_pulses >= pulse_goal
                        time_done = now - scan_start >= args.scan_seconds
                        if pulse_goal > 0:
                            info = (f"scan {scan_pulses}/{pulse_goal} pulses "
                                    f"({now - scan_start:.0f}s)")
                        else:
                            info = (f"scan {now - scan_start:.1f}/"
                                    f"{args.scan_seconds:.1f}s")
                        if active_boxes and not cmd_info.startswith("weed too small"):
                            state = STATE_TRACK
                            last_command = None
                            lost_since = None
                            self._send("X")
                            self._status(STATE_TRACK, "weed found")
                        elif pulse_done or time_done:
                            state = STATE_WAIT
                            self._send("X")
                            done = "full 360 done" if pulse_done else "time limit"
                            self._status(STATE_WAIT,
                                         f"no weed ({done}) - press Find Weed Again")
                        elif now - last_send >= args.repeat:
                            # L/R make both wheels run in opposite directions.
                            # Use a short timed pulse so it rotates, STOPS, rotates.
                            self._send(args.scan_command, args.spin_pulse_ms)
                            last_command = args.scan_command
                            last_send = now
                            scan_pulses += 1

                    elif state == STATE_TRACK:
                        info = cmd_info
                        if not active_boxes or cmd_info.startswith("weed too small"):
                            # Brief dropouts are normal (YOLO flicker). If the
                            # weed stays gone, re-scan automatically.
                            if lost_since is None:
                                lost_since = now
                            if now - lost_since >= args.lost_grace:
                                state = STATE_SCAN
                                scan_start = now
                                scan_pulses = 0
                                last_command = None
                                last_send = now
                                lost_since = None
                                predictor.reset()
                                self._send("X")
                                self._status(STATE_SCAN,
                                             "weed lost - rescanning automatically")
                        else:
                            lost_since = None
                            required_hold = args.turn_hold if cmd in ("A", "D") else args.min_hold
                            if cmd != last_command and (
                                    now - last_change >= required_hold or cmd == "X"):
                                self._send(cmd)
                                last_command = cmd
                                last_change = now
                                last_send = now
                            elif (cmd != "X" and cmd == last_command
                                  and now - last_send >= args.repeat):
                                self._send(cmd)
                                last_send = now

                            # YOLO decides when to spray (target reached from
                            # box size/height); no IR distance gate here.
                            if (args.spray and cmd == "X"
                                    and info.startswith("target reached")
                                    and not (args.spray_once and spray_used)):
                                sprayed_id = self._largest(active)[1]
                                tracker.sprayed.add(sprayed_id)
                                spray_used = True
                                state = STATE_SEQ
                                sequence = [
                                    ("P", args.spray_ms, "spraying"),
                                    ("S", args.back_ms, "backing away"),
                                    ("A", args.turn_ms, "turning left"),
                                ]
                                sequence_index = 0
                                self._send("P", args.spray_ms)
                                last_command = "P"
                                last_change = now
                                last_send = now
                                sequence_end = now + args.spray_ms / 1000.0
                                self._status(STATE_SEQ, "spraying")

                if sharp_raw >= 0:
                    info = f"{info}  IR={sharp_raw}{' BLOCK' if ir_blocked else ''}"

                display_cmd = last_command or (args.scan_command if state == STATE_SCAN else "X")
                overlay = wt.draw_overlay(frame, display_cmd, info,
                                          args.deadzone, latest_target,
                                          args.aim_offset, args.near_bottom)
                self.image_ready.emit(self._to_qimage(overlay))

        except Exception as exc:
            self.log_ready.emit(f"[error] {type(exc).__name__}: {exc}")
        finally:
            wt.send_command(args, None, "X")
            if args.control == "http" and not args.dry_run:
                try:
                    wt.requests.get(f"{args.base_url}/spray?on=0", timeout=1.5)
                except wt.requests.RequestException:
                    pass
            self.log_ready.emit("[info] rover stopped, MOSFET OFF")


ACCENT = "#00e5ff"
ACCENT_SOFT = "#7df3ff"
ACCENT_GREEN = "#38ff9c"
WARN = "#ffb020"
DANGER = "#ff3b6b"
MUTED = "#5b7380"

# Futuristic HUD theme. Kept as a plain string (no f-string) so the CSS braces
# stay readable.
STYLE = """
QMainWindow {
    background: #01040a;
}
QWidget#Root {
    background-color: #01040a;
    background: qradialgradient(cx:0.55, cy:0.35, radius:1.1,
        stop:0 #0b1a2a, stop:0.55 #060d16, stop:1 #01040a);
}
QLabel {
    color: #cfe9f2;
    font-family: "Consolas", "Cascadia Mono", monospace;
}
QLabel#Video {
    background: transparent;
}
QLabel#Title {
    color: #00e5ff;
    font-size: 22px;
    font-weight: 700;
}
QLabel#SubTitle {
    color: #5f8ba0;
    font-size: 11px;
}
QLabel#Clock {
    color: #38ff9c;
    font-size: 16px;
    font-weight: 700;
}
QLabel#Live {
    color: #ff3b6b;
    font-size: 12px;
    font-weight: 700;
}
QFrame#Panel {
    background: rgba(8, 22, 34, 175);
    border: 1px solid rgba(0, 229, 255, 90);
    border-radius: 10px;
}
QFrame#VideoFrame {
    background: #000000;
    border: 2px solid rgba(0, 229, 255, 150);
    border-radius: 10px;
}
QLabel#SectionLabel {
    color: #00e5ff;
    font-size: 11px;
    font-weight: 700;
}
QLabel#StateLabel {
    color: #38ff9c;
    font-size: 24px;
    font-weight: 700;
}
QLabel#InfoLabel {
    color: #8fb8c9;
    font-size: 12px;
}
QPlainTextEdit#Log {
    background: rgba(0, 12, 20, 200);
    color: #38ff9c;
    border: 1px solid rgba(0, 229, 255, 55);
    border-radius: 8px;
    font-family: "Consolas", "Cascadia Mono", monospace;
    font-size: 11px;
    padding: 6px;
}
QPushButton {
    color: #03121a;
    background: #00e5ff;
    border: none;
    border-radius: 8px;
    padding: 12px 16px;
    font-family: "Consolas", "Cascadia Mono", monospace;
    font-size: 14px;
    font-weight: 700;
}
QPushButton:hover {
    background: #7df3ff;
}
QPushButton:pressed {
    background: #00b8cc;
}
QPushButton#FindButton {
    color: #02120a;
    background: #38ff9c;
}
QPushButton#FindButton:hover {
    background: #8dffc6;
}
QPushButton#StopButton {
    color: #1a1000;
    background: #ffb020;
}
QPushButton#StopButton:hover {
    background: #ffc95c;
}
QPushButton#ExitButton {
    color: #ffffff;
    background: #ff3b6b;
}
QPushButton#ExitButton:hover {
    background: #ff6488;
}
QPushButton:disabled {
    background: #22303a;
    color: #5b7380;
}
"""


class VideoLabel(QtWidgets.QLabel):
    """Camera view that keeps the video aspect ratio instead of stretching it."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("Video")
        self.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
        self.setMinimumSize(320, 240)
        self._pixmap = None

    def set_frame(self, image) -> None:
        self._pixmap = QtGui.QPixmap.fromImage(image)
        self._refresh()

    def resizeEvent(self, event) -> None:
        super().resizeEvent(event)
        self._refresh()

    def _refresh(self) -> None:
        if self._pixmap is None or self.width() <= 0 or self.height() <= 0:
            return
        scaled = self._pixmap.scaled(
            self.size(),
            QtCore.Qt.AspectRatioMode.KeepAspectRatio,
            QtCore.Qt.TransformationMode.SmoothTransformation,
        )
        super().setPixmap(scaled)


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self, args):
        super().__init__()
        self._last_cmd = "--"
        self._ir = "--"
        self._blocked = False
        self._target = "--"

        self.setWindowTitle("WEED ROVER // AUTONOMOUS SPRAYER")
        self.setStyleSheet(STYLE)

        root = QtWidgets.QWidget()
        root.setObjectName("Root")
        root.setAttribute(QtCore.Qt.WidgetAttribute.WA_StyledBackground, True)
        self.setCentralWidget(root)

        outer = QtWidgets.QVBoxLayout(root)
        outer.setContentsMargins(18, 14, 18, 12)
        outer.setSpacing(12)
        outer.addWidget(self._build_topbar())

        body = QtWidgets.QHBoxLayout()
        body.setSpacing(14)
        body.addWidget(self._build_video(), 1)
        body.addWidget(self._build_side_panel(), 0)
        outer.addLayout(body, 1)

        outer.addWidget(self._build_footer())

        self._clock = QtCore.QTimer(self)
        self._clock.timeout.connect(self._tick_clock)
        self._clock.start(1000)
        self._tick_clock()

        self._build_worker(args)

    # ------------------------------------------------------------------ HUD
    def _build_topbar(self):
        bar = QtWidgets.QFrame()
        bar.setObjectName("Panel")
        bar.setFixedHeight(74)
        row = QtWidgets.QHBoxLayout(bar)
        row.setContentsMargins(18, 8, 18, 8)

        title_box = QtWidgets.QVBoxLayout()
        title_box.setSpacing(0)
        title = QtWidgets.QLabel("WEED ROVER")
        title.setObjectName("Title")
        sub = QtWidgets.QLabel("AUTONOMOUS TARGETING // YOLO VISION CORE")
        sub.setObjectName("SubTitle")
        title_box.addWidget(title)
        title_box.addWidget(sub)
        row.addLayout(title_box)

        row.addStretch(1)

        self.live_label = QtWidgets.QLabel("\u25cf LIVE")
        self.live_label.setObjectName("Live")
        row.addWidget(self.live_label)
        row.addSpacing(24)

        self.clock_label = QtWidgets.QLabel("--:--:--")
        self.clock_label.setObjectName("Clock")
        row.addWidget(self.clock_label)
        return bar

    def _build_video(self):
        frame = QtWidgets.QFrame()
        frame.setObjectName("VideoFrame")
        lay = QtWidgets.QVBoxLayout(frame)
        lay.setContentsMargins(3, 3, 3, 3)
        self.video = VideoLabel()
        self.video.setText("AWAITING CAMERA FEED...")
        lay.addWidget(self.video, 1)
        return frame

    def _build_side_panel(self):
        panel = QtWidgets.QFrame()
        panel.setObjectName("Panel")
        panel.setFixedWidth(360)
        col = QtWidgets.QVBoxLayout(panel)
        col.setContentsMargins(18, 16, 18, 16)
        col.setSpacing(8)

        col.addWidget(self._section("// SYSTEM STATE"))
        self.state_label = QtWidgets.QLabel("STANDBY")
        self.state_label.setObjectName("StateLabel")
        self.state_label.setWordWrap(True)
        col.addWidget(self.state_label)
        self.info_label = QtWidgets.QLabel("initializing vision core...")
        self.info_label.setObjectName("InfoLabel")
        self.info_label.setWordWrap(True)
        col.addWidget(self.info_label)

        col.addSpacing(8)
        col.addWidget(self._section("// TELEMETRY"))
        self.telemetry = QtWidgets.QLabel("")
        self.telemetry.setObjectName("InfoLabel")
        self.telemetry.setWordWrap(True)
        col.addWidget(self.telemetry)
        self._refresh_telemetry()

        col.addSpacing(8)
        col.addWidget(self._section("// EVENT LOG"))
        self.log = QtWidgets.QPlainTextEdit()
        self.log.setObjectName("Log")
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(500)
        col.addWidget(self.log, 1)

        self.find_button = QtWidgets.QPushButton("FIND WEED")
        self.find_button.setObjectName("FindButton")
        self.stop_button = QtWidgets.QPushButton("STOP ROVER")
        self.stop_button.setObjectName("StopButton")
        self.exit_button = QtWidgets.QPushButton("EXIT")
        self.exit_button.setObjectName("ExitButton")

        col.addSpacing(6)
        col.addWidget(self.find_button)
        bottom = QtWidgets.QHBoxLayout()
        bottom.setSpacing(10)
        bottom.addWidget(self.stop_button, 1)
        bottom.addWidget(self.exit_button, 1)
        col.addLayout(bottom)
        return panel

    def _build_footer(self):
        footer = QtWidgets.QWidget()
        row = QtWidgets.QHBoxLayout(footer)
        row.setContentsMargins(6, 0, 6, 0)
        left = QtWidgets.QLabel("SPUP ROVER OPS // VISION-GUIDED WEED ELIMINATION")
        left.setObjectName("SubTitle")
        right = QtWidgets.QLabel("F11  FULLSCREEN        ESC  EXIT")
        right.setObjectName("SubTitle")
        row.addWidget(left)
        row.addStretch(1)
        row.addWidget(right)
        return footer

    @staticmethod
    def _section(text: str) -> QtWidgets.QLabel:
        label = QtWidgets.QLabel(text)
        label.setObjectName("SectionLabel")
        return label

    # --------------------------------------------------------------- wiring
    def _build_worker(self, args) -> None:
        self.worker = TrackerWorker(args)
        self.worker.image_ready.connect(self.on_image)
        self.worker.status_ready.connect(self.on_status)
        self.worker.log_ready.connect(self.on_log)
        self.worker.finished.connect(self.on_finished)

        self.find_button.clicked.connect(self.worker.request_find)
        self.stop_button.clicked.connect(self.worker.pause_rover)
        self.exit_button.clicked.connect(self.close)
        self.worker.start()

    # -------------------------------------------------------------- updates
    def _tick_clock(self) -> None:
        self.clock_label.setText(time.strftime("%H:%M:%S"))

    def on_image(self, image) -> None:
        self.video.set_frame(image)

    def on_status(self, text: str) -> None:
        state, _, info = text.partition("  |  ")
        self.state_label.setText(state or text)
        self.info_label.setText(info)
        self.state_label.setStyleSheet(f"color: {self._state_color(state)};")

        m = re.search(r"IR=(-?\d+)", info)
        if m:
            self._ir = m.group(1)
        self._blocked = "BLOCK" in info

        if "target reached" in info or "locked" in info:
            self._target = "LOCKED"
        elif "offset=" in info or "centering" in info:
            self._target = "TRACK"
        elif "no weed" in info:
            self._target = "--"
        self._refresh_telemetry()

    def on_log(self, text: str) -> None:
        self.log.appendPlainText(text)
        scrollbar = self.log.verticalScrollBar()
        scrollbar.setValue(scrollbar.maximum())
        if text.startswith("[cmd] "):
            self._last_cmd = text[len("[cmd] "):].split("  for ")[0].strip()
            self._refresh_telemetry()

    def _refresh_telemetry(self) -> None:
        block = "  \u25b2 BLOCK" if self._blocked else ""
        self.telemetry.setText(
            f"CMD  {self._last_cmd:<4}    IR  {self._ir:>5}{block}\n"
            f"TARGET  {self._target}"
        )

    @staticmethod
    def _state_color(state: str) -> str:
        if "SPRAY" in state:
            return ACCENT_GREEN
        if "AVOID" in state:
            return DANGER
        if "STOP" in state or "OFFLINE" in state:
            return MUTED
        if "WAIT" in state:
            return WARN
        if "TRACK" in state:
            return ACCENT_GREEN
        return ACCENT

    def on_finished(self) -> None:
        self.find_button.setEnabled(False)
        self.stop_button.setEnabled(False)
        self.state_label.setText("OFFLINE")
        self.state_label.setStyleSheet(f"color: {MUTED};")
        self.info_label.setText("vision core halted, MOSFET OFF")
        self.live_label.setText("\u25cf OFFLINE")
        self.live_label.setStyleSheet(f"color: {MUTED};")

    # ------------------------------------------------------------- controls
    def keyPressEvent(self, event) -> None:
        key = event.key()
        if key == QtCore.Qt.Key.Key_Escape:
            self.close()
        elif key == QtCore.Qt.Key.Key_F11:
            if self.isFullScreen():
                self.showNormal()
            else:
                self.showFullScreen()
        else:
            super().keyPressEvent(event)

    def closeEvent(self, event) -> None:
        self.worker.stop()
        self.worker.wait(3000)
        event.accept()


def main() -> None:
    args = wt.parse_args()
    if not os.path.isfile(args.model):
        print(f"[error] Model not found: {args.model}", file=sys.stderr)
        sys.exit(1)

    app = QtWidgets.QApplication(sys.argv)
    window = MainWindow(args)
    window.showFullScreen()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
