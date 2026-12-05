@echo off
title Weed Tracker - Preview Only (no movement)
cd /d "%~dp0python"
set "PY=python"
if exist "%~dp0.venv\Scripts\python.exe" set "PY=%~dp0.venv\Scripts\python.exe"
if exist "%~dp0python\.venv\Scripts\python.exe" set "PY=%~dp0python\.venv\Scripts\python.exe"
echo PREVIEW ONLY - the rover will NOT move.
echo.
"%PY%" weed_tracker.py --dry-run --url http://192.168.254.112/stream --base-url http://192.168.254.106
echo.
pause
