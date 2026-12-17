@echo off
title MCT443s Unity-MATLAB ROS2 Bridge Only (Port 10050)
powershell.exe -NoLogo -NoProfile -ExecutionPolicy Bypass -File "%~dp0ros2_ws\launch_bridge_only_for_matlab.ps1"
if errorlevel 1 (
    echo.
    echo [ERROR] MATLAB Bridge launcher exited with code %errorlevel%.
    pause
)
