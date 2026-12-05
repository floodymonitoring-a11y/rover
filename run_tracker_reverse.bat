@echo off
title Weed Tracker - Reversed Steering
cd /d "%~dp0python"
call "%~dp0_find_python.bat"
echo Python: %PY%
echo Starting weed tracker with REVERSED steering...
echo.
"%PY%" weed_tracker.py --url http://192.168.4.50/stream --base-url http://192.168.4.1 --reverse-steer --spray
echo.
pause
