cmake_minimum_required(VERSION 3.8)
project(warrior_nav_controllers)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

set(deps geometry_msgs nav2_core nav2_costmap_2d nav2_util nav_msgs pluginlib
  rclcpp rclcpp_lifecycle tf2 tf2_geometry_msgs tf2_ros)

# ROS-free math, unit-tested on its own.
add_library(pursuit_core STATIC src/pursuit_core.cpp)
set_target_properties(pursuit_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(pursuit_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_library(${PROJECT_NAME} SHARED src/holonomic_pure_pursuit.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} pursuit_core)
ament_target_dependencies(${PROJECT_NAME} ${deps})

pluginlib_export_plugin_description_file(nav2_core holonomic_pure_pursuit_plugin.xml)

install(TARGETS ${PROJECT_NAME} pursuit_core
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(FILES holonomic_pure_pursuit_plugin.xml DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # Prebuilt GTest from the Pixi environment (see warrior_costmap_plugins).
  find_package(ament_cmake_test REQUIRED)
  find_package(GTest REQUIRED)
  add_executable(test_pursuit_core test/test_pursuit_core.cpp)
  target_link_libraries(test_pursuit_core pursuit_core GTest::gtest_main)
  ament_add_test(test_pursuit_core
    COMMAND $<TARGET_FILE:test_pursuit_core>
      --gtest_output=xml:${AMENT_TEST_RESULTS_DIR}/${PROJECT_NAME}/test_pursuit_core.gtest.xml
    RESULT_FILE ${AMENT_TEST_RESULTS_DIR}/${PROJECT_NAME}/test_pursuit_core.gtest.xml)
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(${deps})
ament_package()
