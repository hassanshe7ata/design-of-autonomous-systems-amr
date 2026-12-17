# MCT443s Autonomous AMR — Unity + MATLAB/Simulink + Windows ROS2 Humble

Complete 3D Unity PhysX, MATLAB/Simulink R2024b, and Native Windows ROS2 Humble (Pixi) co-simulation stack for the 4WD skid-steer AMR (Car_1.SLDASM).

## Folder Structure

- MCT443s_AMR_Sim/ — Unity 2022.3 LTS 3D track, Car_1 ArticulationBody physics, HC-SR04 5-ray ultrasonic sensor, IMU, wheel encoders, camera, camera rig switcher, and mission timer HUD.
- os2_ws/ — Native Windows ROS2 Humble workspace (pixi.toml, pixi.lock) with:
  - src/mct443s_amr/ (ekf_localization_node.py, obstacle_avoidance_node.py, lane_detection_node.py, motion_controller_node.py)
  - src/ROS-TCP-Endpoint/ (Unity TCP bridge on port 10050)
  - launch_all_ros2.ps1, launch_bridge_only_for_matlab.ps1, stop_ros2_nodes.ps1
- MATLAB_ROS2_Unity_CoSim.slx — Real-time R2024b Simulink co-simulation model (6-State EKF + Stateflow Obstacle Avoidance + Lane Controller).
- Full_AMR_Simulation.slx, IMU_Model*.slx, State_Flow*.slx, ultrasonic*.slx, wheel_encoder_model.slx — Standalone Simulink models & verification scripts.
- Car_1.SLDASM/ — SolidWorks CAD meshes & URDF.
- Start_ROS2_Autonomous.bat — 1-click launcher for full Python ROS2 autonomy + Unity bridge.
- Start_MATLAB_Bridge_Only.bat — 1-click launcher for Unity TCP bridge when running MATLAB_ROS2_Unity_CoSim.slx.

## Quick Start (First Time on a New Machine)

1. Install [Pixi](https://pixi.sh/) and run inside os2_ws/:
   `powershell
   pixi install
   pixi run python -m pip install --no-deps --no-build-isolation -e src/ROS-TCP-Endpoint
   `
2. **Option A (Python ROS2 Autonomy):** Run Start_ROS2_Autonomous.bat, then open MCT443s_AMR_Sim in Unity (MCT443s -> 4. Enable ROS2 Bridge -> Play).
3. **Option B (MATLAB/Simulink Co-Simulation):** Run Start_MATLAB_Bridge_Only.bat, open MATLAB_ROS2_Unity_CoSim.slx in Simulink and click **Run**, then press **Play** in Unity.
