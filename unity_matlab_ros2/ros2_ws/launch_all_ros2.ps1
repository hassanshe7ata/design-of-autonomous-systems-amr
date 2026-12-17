# launch_all_ros2.ps1
# Launches the complete MCT443s ROS2 Humble stack natively on Windows via Pixi:
#   1. Unity ROS-TCP-Endpoint (127.0.0.1:10050 -> avoids Grafana on port 10000)
#   2. 6-State EKF Localization Node (/imu/data + /wheel_encoders -> /ekf/odom)
#   3. Obstacle Avoidance FSM Node   (/ultrasonic/range -> /avoidance/lane, /avoidance/steer_cmd)
#   4. Camera Lane Detection Node    (/camera/image_raw/compressed -> /lane/lateral_error)
#   5. Pure Pursuit Controller Node  (/ekf/odom + /avoidance/* -> /cmd_vel)
# Press Ctrl+C in this window to stop all nodes cleanly.

$ErrorActionPreference = "Stop"
$env:PATH = "$env:USERPROFILE\.pixi\bin;$env:PATH"
$ws = Split-Path -Parent $MyInvocation.MyCommand.Path
Set-Location $ws
. (Join-Path $ws "stop_ros2_nodes.ps1")

Write-Host "==========================================================" -ForegroundColor Cyan
Write-Host " MCT443s Native Windows ROS2 Humble Stack (Port 10050)" -ForegroundColor Cyan
Write-Host "==========================================================" -ForegroundColor Cyan
Stop-Mct443sRos2Nodes
Start-Sleep -Milliseconds 300
Write-Host "Starting 5 ROS2 nodes... (Open Unity -> MCT443s -> 4. Enable ROS2 Bridge -> Press Play!)"
Write-Host "Press Ctrl+C to stop all nodes." -ForegroundColor Yellow

$tasks = @("bridge", "ekf", "avoidance", "lane", "controller")
$procs = @()

try {
    foreach ($t in $tasks) {
        Write-Host "  [+] Launching: pixi run $t" -ForegroundColor Green
        $p = Start-Process -FilePath "pixi" -ArgumentList @("run", $t) -WorkingDirectory $ws -PassThru -NoNewWindow
        $procs += $p
        Start-Sleep -Milliseconds 600
    }
    Write-Host "`nAll 5 ROS2 nodes running! Monitoring..." -ForegroundColor Cyan
    while ($true) {
        Start-Sleep -Seconds 1
    }
} finally {
    Write-Host "`nStopping all MCT443s ROS2 nodes..." -ForegroundColor Yellow
    Stop-Mct443sRos2Nodes -LauncherProcs $procs
    Write-Host "All nodes stopped." -ForegroundColor Green
}
