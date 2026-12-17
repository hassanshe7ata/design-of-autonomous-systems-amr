# MCT443s Autonomous Mobile Robot — ROS2 Humble + Unity + Simulink Workspace

Native Windows **ROS2 Humble** workspace powered by **Pixi + RoboStack** (no WSL2 or Linux VM required), integrated directly with your Unity 2022.3 LTS simulation (`MCT443s_AMR_Sim`) and MATLAB/Simulink R2024b models (`Full_AMR_Simulation.slx`, `IMU_Model_EKF.slx`).

---

## Architecture & ROS2 Nodes (Section 5.6)

| Node | File | Subscribes | Publishes |
|---|---|---|---|
| **Unity TCP Bridge** | `src/ROS-TCP-Endpoint/.../default_server_endpoint.py` | Unity TCP (`127.0.0.1:10050`) | `/imu/data`, `/wheel_encoders`, `/ultrasonic/range`, `/camera/image_raw/compressed`, `/cmd_vel` |
| **6-State EKF Localization** | `src/mct443s_amr/ekf_localization_node.py` | `/imu/data` (100 Hz), `/wheel_encoders` (50 Hz) | `/ekf/odom` (100 Hz), `/ekf/gyro_bias` |
| **Obstacle Avoidance FSM** | `src/mct443s_amr/obstacle_avoidance_node.py` | `/ultrasonic/range` (50 Hz) | `/avoidance/lane`, `/avoidance/steer_cmd`, `/ultrasonic/status` |
| **Camera Lane Detection** | `src/mct443s_amr/lane_detection_node.py` | `/camera/image_raw/compressed` (20 Hz) | `/lane/lateral_error` |
| **Pure Pursuit Controller** | `src/mct443s_amr/motion_controller_node.py` | `/ekf/odom`, `/avoidance/lane`, `/avoidance/steer_cmd` | `/cmd_vel` (50 Hz) |

> **Port Note:** TCP Port **`10050`** is used instead of `10000` because Grafana occupies port `10000` on this PC.

---

## Quick Start (1 Click)

### 1. Launch Option A — Pure Python ROS2 Humble Stack (5 Nodes)
Double-click **`Start_ROS2_Autonomous.bat`** in the project root folder (or in Unity click **`MCT443s` → `7. Launch ROS2 Autonomous Stack (Auto)`**), then press **Play** in Unity.

*(Or run `.\launch_all_ros2.ps1` inside `ros2_ws/`, or launch individual nodes with `pixi run bridge`, `pixi run ekf`, `pixi run avoidance`, `pixi run lane`, `pixi run controller`.)*

### 1B. Launch Option B — Live MATLAB/Simulink ↔ ROS2 ↔ Unity Co-Simulation
To have **Simulink's actual 6-State EKF + Stateflow + Pure Pursuit Controller** drive Unity's 3D `Car_1` robot live:
1. Double-click **`Start_MATLAB_Bridge_Only.bat`** in the project root folder (or in Unity click **`MCT443s` → `8. Launch Bridge Only (For MATLAB Simulink)`**).
2. Open **`MATLAB_ROS2_Unity_CoSim.slx`** in MATLAB R2024b and click **Run** (wait ~60–95 s on 1st Run until Simulink says **Running**).
3. In Unity (`MCT443s_Task2_Car1.unity`), enable **`MCT443s` → `4. Enable ROS2 Bridge`** and press **Play**!

### 2. Connect Unity (`Car_1.SLDASM`)
1. Open **`MCT443s_AMR_Sim`** in Unity 2022.3 LTS (`Assets/Scenes/MCT443s_Task2_Car1.unity`).
2. Click **`MCT443s` → `4. Enable ROS2 Bridge (127.0.0.1:10050)`**.
3. Press **Play** — Unity connects to `127.0.0.1:10050`, streams IMU, encoders, HC-SR04 ultrasonic, and camera frames into ROS2, and receives autonomous `/cmd_vel` commands!

### 3. Verify Live ROS2 Communication (Section 5.6 Demo)
In a second PowerShell inside `ros2_ws/`:
```powershell
pixi run topics
pixi run nodes
pixi run rqt-graph
```
