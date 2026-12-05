cmake_minimum_required(VERSION 3.16)
project(carehome_task_manager)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
# Install the existing core from this repository without copying or changing it.
ament_python_install_package(task_manager
  PACKAGE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../task_manager")
install(PROGRAMS
  scripts/delivery_task_manager
  scripts/mock_navigation_server
  scripts/mock_smoke_test
  scripts/adaptive_mock_smoke_test
  scripts/request_sender
  scripts/s3_recovery_check
  scripts/people_walker
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
ament_package()
