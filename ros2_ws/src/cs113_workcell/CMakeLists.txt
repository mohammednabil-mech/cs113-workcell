cmake_minimum_required(VERSION 3.8)
project(cs113_workcell)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch rviz worlds DESTINATION share/${PROJECT_NAME})
install(
  PROGRAMS scripts/cell_tasks.py scripts/cell_scene.py scripts/cell_dynamics.py scripts/cell_lib.py scripts/make_world.py
           scripts/cell_vision.py scripts/cell_camera.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
