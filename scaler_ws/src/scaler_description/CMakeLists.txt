cmake_minimum_required(VERSION 3.8)
project(scaler_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  config
  launch
  meshes
  robots
  rviz
  urdf
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
