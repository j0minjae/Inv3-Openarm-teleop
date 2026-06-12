cmake_minimum_required(VERSION 3.8)
project(inverse3)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 14)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

# find_package(eigen REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

include_directories(${PROJECT_SOURCE_DIR}/include 
                    ${EIGEN3_INCLUDE_DIRS}
)
link_directories(${PROJECT_SOURCE_DIR}/lib)


add_executable(inverse3_ros_bridge src/main.cpp src/ros2_bridge/ros2_inverse_bridge.cpp)
ament_target_dependencies(inverse3_ros_bridge 
  rclcpp 
  sensor_msgs
  std_msgs
  geometry_msgs
  Eigen3
)
target_link_libraries(inverse3_ros_bridge ${PROJECT_SOURCE_DIR}/lib/libHaply.HardwareAPI.a)

add_executable(versegrip_status_test src/ros2_bridge/versegrip_status_test.cpp)
target_link_libraries(versegrip_status_test ${PROJECT_SOURCE_DIR}/lib/libHaply.HardwareAPI.a)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  ament_add_gtest(test_bridge_timing test/test_bridge_timing.cpp)
  target_include_directories(test_bridge_timing PRIVATE ${PROJECT_SOURCE_DIR}/include)

  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(
  TARGETS inverse3_ros_bridge versegrip_status_test
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include/ 
)

ament_package()
