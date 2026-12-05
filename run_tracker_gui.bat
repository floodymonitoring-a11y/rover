@echo off
title Weed Rover GUI - PyQt6
cd /d "%~dp0python"
set "PY=python"
if exist "%~dp0.venv\Scripts\python.exe" set "PY=%~dp0.venv\Scripts\python.exe"
if exist "%~dp0python\.venv\Scripts\python.exe" set "PY=%~dp0python\.venv\Scripts\python.exe"
echo Starting weed rover GUI...
echo Camera: http://192.168.254.112/stream
echo Rover:  http://192.168.254.101
echo.
echo It will rotate to find a weed first. After spraying it waits for
echo the "Find Weed Again" button in the GUI.
echo.
"%PY%" weed_tracker_gui.py --url http://192.168.254.112/stream --base-url http://192.168.254.101 --spray
echo.
echo GUI closed.
pause
