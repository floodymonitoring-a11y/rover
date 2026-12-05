@echo off
title Weed Tracker - Preview Only (no movement)
cd /d "C:\Users\User\Desktop\ICARUTECH PROJECTS\spup 2026\rover\python"
echo PREVIEW ONLY - the rover will NOT move.
echo.
python weed_tracker.py --dry-run --url http://192.168.254.112/stream --base-url http://192.168.254.106
echo.
pause
