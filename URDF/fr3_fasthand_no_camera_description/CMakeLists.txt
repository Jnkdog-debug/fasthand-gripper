cmake_minimum_required(VERSION 3.8)
project(fr3_fasthand_no_camera_description)

find_package(ament_cmake REQUIRED)
install(DIRECTORY urdf meshes DESTINATION share/${PROJECT_NAME})
install(FILES LICENSE NOTICE README.md DESTINATION share/${PROJECT_NAME})
ament_package()
