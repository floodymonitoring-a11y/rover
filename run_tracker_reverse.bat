@echo off
title Weed Tracker - Reversed Steering
cd /d "C:\Users\User\Desktop\ICARUTECH PROJECTS\spup 2026\rover\python"
echo Starting weed tracker with REVERSED steering...
echo.
python weed_tracker.py --url http://192.168.254.112/stream --base-url http://192.168.254.106 --reverse-steer --spray
echo.
pause
