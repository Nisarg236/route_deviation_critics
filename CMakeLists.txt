cmake_minimum_required(VERSION 3.10)
project(route_deviation_critics)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)

set(dependencies
  builtin_interfaces
  dwb_core
  dwb_msgs
  geometry_msgs
  nav2_mppi_controller
  nav2_ros_common
  nav_2d_msgs
  nav_msgs
  pluginlib
  rcl_interfaces
  rclcpp
  std_msgs
  visualization_msgs
)
foreach(dep IN LISTS dependencies)
  find_package(${dep} REQUIRED)
endforeach()

add_library(${PROJECT_NAME} SHARED
  src/route_deviation.cpp
  src/dwb_route_deviation_critic.cpp
  src/mppi_route_deviation_critic.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
foreach(dep IN LISTS dependencies)
  target_link_libraries(${PROJECT_NAME} PUBLIC ${${dep}_TARGETS})
endforeach()

pluginlib_export_plugin_description_file(dwb_core dwb_critics_plugin.xml)
pluginlib_export_plugin_description_file(nav2_mppi_controller mppi_critics_plugin.xml)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include/)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_route_deviation test/test_route_deviation.cpp)
  target_link_libraries(test_route_deviation ${PROJECT_NAME})
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(${dependencies})

ament_package()
