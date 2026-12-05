@echo off
title Weed Tracker - ESP32 Rover
cd /d "%~dp0python"
call "%~dp0_find_python.bat"
echo Python: %PY%
echo Starting weed tracker...
echo Camera: http://192.168.4.50/stream
echo Rover:  http://192.168.4.1
echo Press q or ESC in the video window to stop.
echo.
"%PY%" weed_tracker.py --url http://192.168.4.50/stream --base-url http://192.168.4.1 --spray
echo.
echo Tracker closed.
pause
