cmake_minimum_required(VERSION 3.16)
project(uav_gazebo)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(gz-sim8 REQUIRED)

add_library(uav_plant_system SHARED src/uav_plant_system.cpp)
# gz-sim exports its GUI and media dependencies; do not load what is not used.
target_link_options(uav_plant_system PRIVATE -Wl,--as-needed)
target_compile_options(uav_plant_system PRIVATE -Wall -Wextra)
target_link_libraries(uav_plant_system
  gz-sim8::gz-sim8
  gz-plugin2::register
)

install(TARGETS uav_plant_system LIBRARY DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch worlds DESTINATION share/${PROJECT_NAME})

ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/uav_gazebo.dsv.in")
ament_package()
