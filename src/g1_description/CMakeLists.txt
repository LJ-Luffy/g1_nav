cmake_minimum_required(VERSION 3.8)
project(g1_description)

find_package(ament_cmake REQUIRED)

# The geometry is vendored unchanged from Unitree's official repository.
install(DIRECTORY urdf meshes
  DESTINATION share/${PROJECT_NAME})
install(FILES LICENSE UPSTREAM.md
  DESTINATION share/${PROJECT_NAME})

ament_package()
