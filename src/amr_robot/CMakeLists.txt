cmake_minimum_required(VERSION 3.8)
project(amr_robot)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch config urdf worlds meshes ui
  DESTINATION share/${PROJECT_NAME}
)

# Python nodes (lane detection, PID / pure pursuit, manual drive test)
install(
  PROGRAMS
    scripts/lane_detector.py
    scripts/pid_controller.py
    scripts/pure_pursuit_controller.py
    scripts/two_loop_controller.py
    scripts/imu_noise.py
    scripts/state_estimator.py
    scripts/ultrasonic_sim.py
    scripts/obstacle_detector.py
    scripts/lane_manager.py
    scripts/supervisor.py
    scripts/drive_test.py
    scripts/evaluate_run.py
  DESTINATION lib/${PROJECT_NAME}
)
install(FILES scripts/camera_params.py DESTINATION lib/${PROJECT_NAME})

ament_package()
