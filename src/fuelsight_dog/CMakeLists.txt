cmake_minimum_required(VERSION 3.8)
project(fuelsight_dog NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config dae launch urdf DESTINATION share/${PROJECT_NAME})

ament_package()
