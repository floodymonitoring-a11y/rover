@echo off
title Weed Tracker - Preview Only (no movement)
cd /d "%~dp0python"
call "%~dp0_find_python.bat"
echo Python: %PY%
echo PREVIEW ONLY - the rover will NOT move.
echo.
"%PY%" weed_tracker.py --dry-run --url http://192.168.4.50/stream --base-url http://192.168.4.1
echo.
pause
