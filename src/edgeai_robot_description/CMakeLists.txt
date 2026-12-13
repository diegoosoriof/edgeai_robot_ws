cmake_minimum_required(VERSION 3.8)
project(edgeai_robot_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY
    launch
    urdf
    worlds
    rviz
    config
    maps
    models
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/generate_rescue_targets.py scripts/velocity_adapter.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(rescue_arena test/test_rescue_arena.py)
endif()

ament_package()
