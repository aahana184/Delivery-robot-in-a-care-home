cmake_minimum_required(VERSION 3.16)
project(carehome_navigation)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/navigate_to_room scripts/blocked_door_check scripts/blockage_detector
        scripts/delivery_blockage_check scripts/nav2_bringup DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
ament_package()
