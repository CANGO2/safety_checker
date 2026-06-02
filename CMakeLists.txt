cmake_minimum_required(VERSION 3.8)
project(safety_checker)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(cango_msgs REQUIRED)

find_package(PCL REQUIRED)
find_package(pcl_conversions REQUIRED)

set(TARGET_NAME safety_checker)

add_executable(${TARGET_NAME}
  src/safety_checker.cpp
)

target_compile_features(${TARGET_NAME} PUBLIC cxx_std_17)

ament_target_dependencies(${TARGET_NAME}
  rclcpp
  std_msgs
  sensor_msgs
  visualization_msgs
  cango_msgs
  pcl_conversions
)

target_include_directories(${TARGET_NAME} PUBLIC
  ${PCL_INCLUDE_DIRS}
)

target_link_libraries(${TARGET_NAME}
  ${PCL_LIBRARIES}
)

add_library(${TARGET_NAME}_component SHARED
  src/safety_checker.cpp
)

target_compile_definitions(${TARGET_NAME}_component PRIVATE SAFETY_CHECKER_COMPOSITION_BUILD)
target_compile_features(${TARGET_NAME}_component PUBLIC cxx_std_17)

ament_target_dependencies(${TARGET_NAME}_component
  rclcpp
  rclcpp_components
  std_msgs
  sensor_msgs
  visualization_msgs
  cango_msgs
  pcl_conversions
)

target_include_directories(${TARGET_NAME}_component PUBLIC
  ${PCL_INCLUDE_DIRS}
)

target_link_libraries(${TARGET_NAME}_component
  ${PCL_LIBRARIES}
)

rclcpp_components_register_nodes(${TARGET_NAME}_component "ObstacleSafetyNode")

install(TARGETS ${TARGET_NAME}
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS ${TARGET_NAME}_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

ament_package()
