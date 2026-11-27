cmake_minimum_required(VERSION 3.8)
project(gesture_arm_sim)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY urdf config worlds launch maps models rviz scripts
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/arm_pick_place_server.py
  scripts/warehouse_mission.py
  scripts/teleop_loading_arm.py
  scripts/teleop_unloading_arm.py
  scripts/gesture_teleop.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
