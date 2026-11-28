cmake_minimum_required(VERSION 3.8)
project(amr_description)

find_package(ament_cmake REQUIRED)

install(
  FILES
    amr_base.urdf.xacro
    amr_base.urdf
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY
    config
    meshes
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
