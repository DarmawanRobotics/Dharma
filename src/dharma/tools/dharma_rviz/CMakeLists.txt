cmake_minimum_required(VERSION 3.10)
project(dharma_rviz)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(dharma_interfaces REQUIRED)

# Pure helpers (no Qt, no rclcpp): status names, colours, staleness, formatting, YAML.
add_library(${PROJECT_NAME}_common STATIC
  src/common/format.cpp
  src/common/names.cpp
  src/common/staleness.cpp
  src/common/tones.cpp
  src/common/yaml.cpp
)
set_target_properties(${PROJECT_NAME}_common PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}_common PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
ament_target_dependencies(${PROJECT_NAME}_common diagnostic_msgs dharma_interfaces)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_common test/test_common.cpp)
  target_link_libraries(test_common ${PROJECT_NAME}_common)
endif()

ament_package()
