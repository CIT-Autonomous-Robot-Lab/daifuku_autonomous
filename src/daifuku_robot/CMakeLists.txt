cmake_minimum_required(VERSION 3.19)
project(daifuku_robot)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(imu_throttle src/imu_throttle.cpp)
target_compile_features(imu_throttle PRIVATE cxx_std_17)
target_link_libraries(imu_throttle PRIVATE rclcpp::rclcpp ${sensor_msgs_TARGETS})
install(TARGETS imu_throttle DESTINATION lib/${PROJECT_NAME})

ament_python_install_package(daifuku_robot_launch
  PACKAGE_DIR launch/daifuku_robot_launch
)
install(DIRECTORY launch src
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
)
foreach(NODE_SCRIPT prepare_mid360_imu.py joy_teleop.py)
  configure_file(scripts/node.in "${NODE_SCRIPT}" @ONLY)
  file(CHMOD "${CMAKE_CURRENT_BINARY_DIR}/${NODE_SCRIPT}"
    PERMISSIONS OWNER_READ OWNER_WRITE OWNER_EXECUTE GROUP_READ GROUP_EXECUTE
    WORLD_READ WORLD_EXECUTE)
  install(PROGRAMS "${CMAKE_CURRENT_BINARY_DIR}/${NODE_SCRIPT}"
    DESTINATION lib/${PROJECT_NAME})
endforeach()
install(FILES
  src/joy_buttons.py
  src/joy_motor.py
  src/joy_yaw.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  set(ament_cmake_flake8_CONFIG_FILE
    "${CMAKE_CURRENT_SOURCE_DIR}/../../.flake8")
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(joy_tunes test/test_joy_tunes.py)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_joy_teleop_launch.py TIMEOUT 30
    ENV ROS_DOMAIN_ID=79 ROS_LOCALHOST_ONLY=1)
  add_launch_test(test/test_joy_yaw_launch.py TIMEOUT 30
    ENV ROS_DOMAIN_ID=80 ROS_LOCALHOST_ONLY=1)
  add_launch_test(test/test_imu_throttle_launch.py TIMEOUT 60
    ENV ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1)
  add_launch_test(test/test_mid360_recovery_launch.py TIMEOUT 45
    ENV ROS_DOMAIN_ID=78 ROS_LOCALHOST_ONLY=1)
endif()

ament_package()
