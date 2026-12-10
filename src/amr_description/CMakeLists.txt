cmake_minimum_required(VERSION 3.8)

project(amr_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY
    urdf
    launch
    worlds
    config
    maps

  DESTINATION share/${PROJECT_NAME}

  PATTERN "__pycache__" EXCLUDE
  PATTERN "*_backup.py" EXCLUDE
  PATTERN "warehouse_mappin" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

ament_package()