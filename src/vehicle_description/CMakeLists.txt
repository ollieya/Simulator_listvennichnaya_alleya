cmake_minimum_required(VERSION 3.0.2)
project(vehicle_description)
find_package(catkin REQUIRED)
catkin_package()
install(DIRECTORY urdf config meshes DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
catkin_install_python(PROGRAMS scripts/verify_shuttle.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

# Editable, deterministic visual geometry source is shipped with the meshes.
install(PROGRAMS scripts/generate_visual_meshes.py
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/scripts)
