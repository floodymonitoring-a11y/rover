@echo off
title Weed Rover GUI - PyQt6
cd /d "%~dp0python"
call "%~dp0_find_python.bat"
echo Python: %PY%
echo Starting weed rover GUI...
echo Camera: http://192.168.4.50/stream
echo Rover:  http://192.168.4.1
echo.
echo It will rotate to find a weed first. After spraying it waits for
echo the "Find Weed Again" button in the GUI.
echo.
"%PY%" weed_tracker_gui.py --url http://192.168.4.50/stream --base-url http://192.168.4.1 --spray
echo.
echo GUI closed.
pause
