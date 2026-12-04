cmake_minimum_required(VERSION 3.8)
project(amr_robot)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch config urdf worlds
  DESTINATION share/${PROJECT_NAME}
)

# Python nodes (lane detection, lane controller, manual drive test)
install(
  PROGRAMS
    scripts/lane_detector.py
    scripts/lane_controller.py
    scripts/drive_test.py
    scripts/evaluate_run.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
