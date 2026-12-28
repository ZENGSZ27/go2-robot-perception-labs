cmake_minimum_required(VERSION 3.8)
project(go2_edu_description)

find_package(ament_cmake REQUIRED)
install(DIRECTORY urdf dae DESTINATION share/${PROJECT_NAME})
install(FILES LICENSE DESTINATION share/${PROJECT_NAME})
ament_package()
