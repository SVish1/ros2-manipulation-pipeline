cmake_minimum_required(VERSION 3.8)
project(manipulation_skills)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(manipulation_interfaces REQUIRED)

set(dependencies
  rclcpp
  rclcpp_action
  geometry_msgs
  moveit_msgs
  shape_msgs
  manipulation_interfaces
)

add_library(${PROJECT_NAME}_lib
  src/move_goal_builder.cpp
  src/move_to_pose_server.cpp
)
target_include_directories(${PROJECT_NAME}_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}_lib ${dependencies})

add_executable(move_to_pose_server src/main.cpp)
target_link_libraries(move_to_pose_server ${PROJECT_NAME}_lib)
ament_target_dependencies(move_to_pose_server ${dependencies})

install(TARGETS ${PROJECT_NAME}_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS move_to_pose_server
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_move_goal_builder test/test_move_goal_builder.cpp)
  target_link_libraries(test_move_goal_builder ${PROJECT_NAME}_lib)
  ament_target_dependencies(test_move_goal_builder ${dependencies})

  ament_add_gtest(test_move_to_pose_server test/test_move_to_pose_server.cpp TIMEOUT 120)
  target_link_libraries(test_move_to_pose_server ${PROJECT_NAME}_lib)
  ament_target_dependencies(test_move_to_pose_server ${dependencies})
endif()

ament_package()
