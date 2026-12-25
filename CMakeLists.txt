cmake_minimum_required(VERSION 3.8)
project(voronoi_global_planner)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)
find_package(ament_cmake REQUIRED)
foreach(dep rclcpp rclcpp_lifecycle nav2_core nav2_costmap_2d nav_msgs geometry_msgs
    pluginlib tf2_ros)
  find_package(${dep} REQUIRED)
endforeach()

add_library(voronoi_core SHARED src/field.cpp src/planner.cpp src/path_processor.cpp
  src/start_escape.cpp)
target_include_directories(voronoi_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
ament_target_dependencies(voronoi_core nav2_core nav2_costmap_2d geometry_msgs)

add_library(voronoi_global_planner SHARED src/voronoi_planner.cpp)
target_include_directories(voronoi_global_planner PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(voronoi_global_planner voronoi_core)
ament_target_dependencies(voronoi_global_planner rclcpp rclcpp_lifecycle nav2_core
  nav2_costmap_2d nav_msgs geometry_msgs pluginlib tf2_ros)
pluginlib_export_plugin_description_file(nav2_core plugins.xml)

install(TARGETS voronoi_core voronoi_global_planner
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY docs/ DESTINATION share/${PROJECT_NAME}/docs)
install(FILES README.md LICENSE DESTINATION share/${PROJECT_NAME})
ament_export_include_directories(include)
ament_export_libraries(voronoi_core voronoi_global_planner)
ament_export_dependencies(rclcpp rclcpp_lifecycle nav2_core nav2_costmap_2d
  nav_msgs geometry_msgs pluginlib tf2_ros)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(AMENT_LINT_AUTO_EXCLUDE ament_cmake_cppcheck)
  ament_lint_auto_find_test_dependencies()
  ament_cppcheck(LIBRARIES googletest INCLUDE_DIRS "${CMAKE_CURRENT_SOURCE_DIR}/include")

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_path_processor test/test_path_processor.cpp)
  target_link_libraries(test_path_processor voronoi_core)
  ament_target_dependencies(test_path_processor nav2_core nav2_costmap_2d geometry_msgs)
  ament_add_gtest(test_voronoi test/test_voronoi.cpp)
  target_link_libraries(test_voronoi voronoi_core)
  ament_target_dependencies(test_voronoi nav2_core nav2_costmap_2d geometry_msgs)
  ament_add_gtest(test_start_escape test/test_start_escape.cpp)
  target_link_libraries(test_start_escape voronoi_core)
  ament_target_dependencies(test_start_escape nav2_core nav2_costmap_2d geometry_msgs)
  ament_add_gtest(test_plugin test/test_plugin.cpp
    ENV "ROS_DOMAIN_ID=197" "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST"
    APPEND_ENV "AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}")
  target_link_libraries(test_plugin voronoi_global_planner)
  ament_target_dependencies(test_plugin rclcpp rclcpp_lifecycle nav2_core nav2_costmap_2d
    nav_msgs geometry_msgs pluginlib tf2_ros)
endif()
ament_package()
