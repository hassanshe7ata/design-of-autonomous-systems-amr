cmake_minimum_required(VERSION 3.8)
project(amr_robot)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch config urdf worlds meshes ui
  DESTINATION share/${PROJECT_NAME}
)

# Python nodes (simulation and real robot)
install(
  PROGRAMS
    scripts/lane_detector.py
    scripts/camera_web.py
    scripts/pure_pursuit_controller.py
    scripts/imu_noise.py
    scripts/state_estimator.py
    scripts/ultrasonic_sim.py
    scripts/obstacle_detector.py
    scripts/lane_manager.py
    scripts/supervisor.py
    scripts/keyboard_drive.py
    scripts/evaluate_run.py
    scripts/md02_driver.py
    scripts/mpu6050_driver.py
    scripts/hcsr04_driver.py
    scripts/mission_console.py
    scripts/floor_calibration.py
  DESTINATION lib/${PROJECT_NAME}
)
# imported by md02_driver.py and mpu6050_driver.py
install(FILES scripts/i2c_device.py DESTINATION lib/${PROJECT_NAME})

ament_package()
