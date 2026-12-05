@echo off
title Weed Tracker - ESP32 Rover
cd /d "C:\Users\User\Desktop\ICARUTECH PROJECTS\spup 2026\rover\python"
echo Starting weed tracker...
echo Camera: http://192.168.254.112/stream
echo Rover:  http://192.168.254.106
echo Press q or ESC in the video window to stop.
echo.
python weed_tracker.py --url http://192.168.254.112/stream --base-url http://192.168.254.106 --spray
echo.
echo Tracker closed.
pause
