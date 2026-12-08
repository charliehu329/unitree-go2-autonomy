cmake_minimum_required(VERSION 3.8)
project(go2_navigation)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch worlds config xacro maps maze rviz
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/maze_gen.py scripts/sdf_to_map.py scripts/set_initial_pose.py scripts/clean_sim.sh scripts/climb_stairs.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
