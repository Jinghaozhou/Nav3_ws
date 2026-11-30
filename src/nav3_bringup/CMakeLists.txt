cmake_minimum_required(VERSION 3.16)
project(nav3_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)
install(PROGRAMS scripts/prewarm_pct.py scripts/bringup_status.py scripts/gravity_frame.py
  scripts/collision_ground_filter.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_ground_filter test/test_ground_filter.py TIMEOUT 30
    APPEND_ENV ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1)
  ament_add_pytest_test(test_ground_filter_node test/test_ground_filter_node.py TIMEOUT 30
    APPEND_ENV ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1)
endif()

ament_package()
