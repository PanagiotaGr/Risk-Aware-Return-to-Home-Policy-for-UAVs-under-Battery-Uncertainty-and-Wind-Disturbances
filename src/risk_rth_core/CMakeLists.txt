cmake_minimum_required(VERSION 3.8)
project(risk_rth_core NONE)

# Exposes the repository's pure-Python research library to a colcon workspace,
# so `colcon build` is enough and no separate `pip install` is needed.
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(risk_rth
  PACKAGE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../risk_rth"
  VERSION "0.2.0"
)

ament_package()
