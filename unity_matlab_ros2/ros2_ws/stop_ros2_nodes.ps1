# stop_ros2_nodes.ps1
# Stops any lingering MCT443s ROS2 bridge/autonomy Python/Pixi processes and frees port 10050.

function Stop-Mct443sRos2Nodes {
    param([System.Diagnostics.Process[]]$LauncherProcs = @())

    foreach ($p in $LauncherProcs) {
        if ($p -and -not $p.HasExited) {
            & taskkill.exe /PID $p.Id /T /F 2>$null | Out-Null
        }
    }

    Get-NetTCPConnection -LocalPort 10050 -State Listen -ErrorAction SilentlyContinue | ForEach-Object {
        $proc = Get-CimInstance Win32_Process -Filter "ProcessId=$($_.OwningProcess)" -ErrorAction SilentlyContinue
        if ($proc -and $proc.Name -eq "python.exe") {
            Stop-Process -Id $proc.ProcessId -Force -ErrorAction SilentlyContinue
        }
    }

    Get-CimInstance Win32_Process -Filter "Name='python.exe'" -ErrorAction SilentlyContinue | Where-Object {
        $_.CommandLine -like "*ros_tcp_endpoint*" -or
        $_.CommandLine -like "*src/mct443s_amr/*" -or
        $_.CommandLine -like "*src\mct443s_amr\*"
    } | ForEach-Object {
        Stop-Process -Id $_.ProcessId -Force -ErrorAction SilentlyContinue
    }
}

if ($MyInvocation.InvocationName -ne '.') {
    Stop-Mct443sRos2Nodes
}
