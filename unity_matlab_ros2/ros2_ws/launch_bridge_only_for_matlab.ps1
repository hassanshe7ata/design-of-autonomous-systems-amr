# launch_bridge_only_for_matlab.ps1
# Use this when driving Unity live from Simulink (MATLAB_ROS2_Unity_CoSim.slx)!
# Starts ONLY the Unity ROS-TCP-Endpoint on port 10050 so Simulink's own
# 6-State EKF + Stateflow Obstacle Avoidance + Pure Pursuit Controller control Car_1.

$env:PATH = "$env:USERPROFILE\.pixi\bin;$env:PATH"
$env:ROS_DOMAIN_ID = "0"
$env:RMW_IMPLEMENTATION = "rmw_cyclonedds_cpp"
$ws = Split-Path -Parent $MyInvocation.MyCommand.Path
Set-Location $ws
. (Join-Path $ws "stop_ros2_nodes.ps1")

Stop-Mct443sRos2Nodes
Start-Sleep -Milliseconds 300

Write-Host "==========================================================" -ForegroundColor Cyan
Write-Host " Unity <-> ROS2 Bridge for MATLAB/Simulink Co-Simulation" -ForegroundColor Cyan
Write-Host " Listening on 0.0.0.0:10050 (Domain 0)" -ForegroundColor Cyan
Write-Host " 1. Open MATLAB_ROS2_Unity_CoSim.slx in Simulink & hit Run" -ForegroundColor Yellow
Write-Host "    (Wait until Simulink says 'Running' (~60-95s on 1st Run) so /cmd_vel starts!)" -ForegroundColor Gray
Write-Host " 2. Open Unity -> MCT443s -> 4. Enable ROS2 Bridge -> Play" -ForegroundColor Yellow
Write-Host " * Or press Ctrl+C and run Start_ROS2_Autonomous.bat for instant Python ROS2 autonomy!" -ForegroundColor Green
Write-Host "==========================================================" -ForegroundColor Cyan

try {
    pixi run bridge
} finally {
    Stop-Mct443sRos2Nodes
}
