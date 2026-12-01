cmake_minimum_required(VERSION 3.8)
project(scara_topload_description)
find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch meshes urdf worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/plot_demo.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/scara_kinematics.py DESTINATION lib/${PROJECT_NAME})

ament_package()
