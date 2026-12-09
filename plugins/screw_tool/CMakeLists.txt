# Gazebo Harmonic system plugin for the screw-and-nut mechanism and the power tool.
#   cmake -S plugins/screw_tool -B plugins/screw_tool/build && cmake --build plugins/screw_tool/build
# The launch file builds it if it is missing and adds plugins/screw_tool/build to GZ_SIM_SYSTEM_PLUGIN_PATH.
cmake_minimum_required(VERSION 3.16)
project(screw_tool_system CXX)
set(CMAKE_CXX_STANDARD 17)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(gz-transport13 REQUIRED)
add_library(ScrewToolSystem SHARED ScrewToolSystem.cc)
target_link_libraries(ScrewToolSystem PRIVATE gz-sim8::gz-sim8 gz-plugin2::register gz-transport13::gz-transport13)
