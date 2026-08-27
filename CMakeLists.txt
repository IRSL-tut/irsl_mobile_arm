cmake_minimum_required(VERSION 3.8)

project(irsl_mobile_arm)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config gazebo_models launch map model world
  DESTINATION share/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS
)
install(PROGRAMS
  node/dummy_odom_node.py
  node/odom_trajectory_to_twist_server.py
  script/make_plan_sample.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
