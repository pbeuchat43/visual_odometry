# Copyright (c) 2026 Paul N. Beuchat. MIT License.
# Build only the composable node. NVIDIA's Debian CMake packages embed
# /opt/ros/jazzy paths, while the workstation runtime uses an isolated prefix.
cmake_minimum_required(VERSION 3.22)
project(workstation_vslam LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(src "${WRAPPER_SOURCE}/isaac_ros_visual_slam")
file(GLOB impl CONFIGURE_DEPENDS "${src}/src/impl/*.cpp")
add_library(visual_slam_node SHARED "${src}/src/visual_slam_node.cpp" ${impl})
include(GenerateExportHeader)
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/cv_bridge")
generate_export_header(visual_slam_node BASE_NAME cv_bridge
  EXPORT_FILE_NAME "${CMAKE_CURRENT_BINARY_DIR}/cv_bridge/cv_bridge_export.h")
target_compile_options(visual_slam_node PRIVATE -include cstdint)
target_include_directories(visual_slam_node PRIVATE
  "${src}/include" "${WRAPPER_SOURCE}/cuvslam/libs"
  "${CMAKE_INSTALL_PREFIX}/include/visual_odometry_interfaces"
  "${NVIDIA_ROS}/include" "${NVIDIA_ROS}/include/isaac_ros_visual_slam_interfaces"
  "${CUDA_PREFIX}/include" "${MATH_PREFIX}/include" "${VPI_PREFIX}/include"
  "${BOOST_PREFIX}/include" "${CV_BRIDGE_HEADERS}" "${CMAKE_CURRENT_BINARY_DIR}"
  "${PIXI_PREFIX}/include/eigen3" "${PIXI_PREFIX}/include/opencv4")
# RoboStack installs ROS package headers under include/<pkg>/<pkg>/.
file(GLOB include_roots LIST_DIRECTORIES true "${PIXI_PREFIX}/include/*")
foreach(directory IN LISTS include_roots)
  get_filename_component(name "${directory}" NAME)
  if(IS_DIRECTORY "${directory}/${name}")
    target_include_directories(visual_slam_node PRIVATE "${directory}")
  endif()
endforeach()
target_include_directories(visual_slam_node PRIVATE "${PIXI_PREFIX}/include")
target_link_directories(visual_slam_node PRIVATE
  "${CMAKE_INSTALL_PREFIX}/lib" "${NVIDIA_ROS}/lib" "${BOOST_PREFIX}/lib"
  "${CUDA_PREFIX}/lib" "${VPI_PREFIX}/lib/x86_64-linux-gnu" "${PIXI_PREFIX}/lib")
target_link_options(visual_slam_node PRIVATE -Wl,-z,defs)
target_link_libraries(visual_slam_node PRIVATE
  visual_odometry_interfaces__rosidl_typesupport_cpp
  boost_thread boost_chrono libstatistics_collector pthread rmw console_bridge
  tf2_msgs__rosidl_typesupport_cpp cudart nvvpi isaac_ros_common isaac_ros_nitros
  isaac_ros_nitros_image_type isaac_ros_visual_slam_interfaces__rosidl_typesupport_cpp
  cuvslam tf2 tf2_ros rclcpp component_manager rcutils rcl class_loader rcpputils
  nav_msgs__rosidl_typesupport_cpp geometry_msgs__rosidl_typesupport_cpp
  sensor_msgs__rosidl_typesupport_cpp visualization_msgs__rosidl_typesupport_cpp
  diagnostic_msgs__rosidl_typesupport_cpp std_msgs__rosidl_typesupport_cpp
  statistics_msgs__rosidl_typesupport_cpp tracetools)
install(TARGETS visual_slam_node LIBRARY DESTINATION lib)
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/isaac_ros_visual_slam"
  "nvidia::isaac_ros::visual_slam::VisualSlamNode;lib/libvisual_slam_node.so\n")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/isaac_ros_visual_slam"
  DESTINATION share/ament_index/resource_index/rclcpp_components)
