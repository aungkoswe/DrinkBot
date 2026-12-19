cmake_minimum_required(VERSION 3.10)
project(drinkbot_gazebo_grasp)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(drinkbot_msgs REQUIRED)

# ---- Gazebo Classic headers/libraries (v13) ----
# gazebo_ros on Humble does NOT export an imported CMake target named
# gazebo_ros::gazebo_ros (namespaced targets only exist in newer distros),
# so linking it aborted the whole colcon build with
#   Target "grasp_manager" links to target "gazebo_ros::gazebo_ros"
#   but the target was not found.
# This plugin therefore does not use gazebo_ros at all (grasp_manager.cpp
# runs a plain rclcpp node on its own executor thread) and links against
# the vanilla Gazebo Classic CMake config shipped by libgazebo11-dev,
# falling back to the ament gazebo_dev wrapper if that config is absent.
find_package(gazebo QUIET)
if(NOT gazebo_FOUND)
  find_package(gazebo_dev REQUIRED)
  set(GAZEBO_INCLUDE_DIRS ${gazebo_dev_INCLUDE_DIRS})
  set(GAZEBO_LIBRARY_DIRS ${gazebo_dev_LIBRARY_DIRS} /usr/lib/x86_64-linux-gnu)
  set(GAZEBO_LIBRARIES ${gazebo_dev_LIBRARIES})
endif()

link_directories(${GAZEBO_LIBRARY_DIRS})

add_library(grasp_manager SHARED src/grasp_manager.cpp)
target_include_directories(grasp_manager PRIVATE ${GAZEBO_INCLUDE_DIRS})
ament_target_dependencies(grasp_manager rclcpp drinkbot_msgs)
target_link_libraries(grasp_manager ${GAZEBO_LIBRARIES})

# Installed under share/<pkg>/lib because sim.launch.py prepends
# get_package_share_directory("drinkbot_gazebo_grasp")/lib to
# GAZEBO_PLUGIN_PATH -- that is the directory gzserver scans for
# libgrasp_manager.so when the world requests the plugin.
install(TARGETS grasp_manager
  LIBRARY DESTINATION share/${PROJECT_NAME}/lib
)

ament_package()
