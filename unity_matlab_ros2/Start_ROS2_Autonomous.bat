@echo off
title MCT443s ROS2 Autonomous Stack (Port 10050)
powershell.exe -NoLogo -NoProfile -ExecutionPolicy Bypass -File "%~dp0ros2_ws\launch_all_ros2.ps1"
if errorlevel 1 (
    echo.
    echo [ERROR] ROS2 Autonomous launcher exited with code %errorlevel%.
    pause
)
