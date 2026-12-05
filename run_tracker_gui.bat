@echo off
title Weed Rover GUI - PyQt6
cd /d "C:\Users\User\Desktop\ICARUTECH PROJECTS\spup 2026\rover\python"
echo Starting weed rover GUI...
echo Camera: http://192.168.254.112/stream
echo Rover:  http://192.168.254.101
echo.
echo It will rotate to find a weed first. After spraying it waits for
echo the "Find Weed Again" button in the GUI.
echo.
python weed_tracker_gui.py --url http://192.168.254.112/stream --base-url http://192.168.254.101 --spray
echo.
echo GUI closed.
pause
