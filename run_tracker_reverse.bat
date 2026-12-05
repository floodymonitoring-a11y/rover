@echo off
title Weed Tracker - Reversed Steering
cd /d "%~dp0python"
set "PY=python"
if exist "%~dp0.venv\Scripts\python.exe" set "PY=%~dp0.venv\Scripts\python.exe"
if exist "%~dp0python\.venv\Scripts\python.exe" set "PY=%~dp0python\.venv\Scripts\python.exe"
echo Starting weed tracker with REVERSED steering...
echo.
"%PY%" weed_tracker.py --url http://192.168.254.112/stream --base-url http://192.168.254.106 --reverse-steer --spray
echo.
pause
