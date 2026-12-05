@echo off
title Weed Tracker - ESP32 Rover
cd /d "%~dp0python"
set "PY=python"
if exist "%~dp0.venv\Scripts\python.exe" set "PY=%~dp0.venv\Scripts\python.exe"
if exist "%~dp0python\.venv\Scripts\python.exe" set "PY=%~dp0python\.venv\Scripts\python.exe"
echo Starting weed tracker...
echo Camera: http://192.168.254.112/stream
echo Rover:  http://192.168.254.106
echo Press q or ESC in the video window to stop.
echo.
"%PY%" weed_tracker.py --url http://192.168.254.112/stream --base-url http://192.168.254.106 --spray
echo.
echo Tracker closed.
pause
