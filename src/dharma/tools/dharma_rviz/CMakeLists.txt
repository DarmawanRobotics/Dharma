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
find_package(geometry_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

# Pure helpers (no Qt, no rclcpp): status names, colours, staleness, formatting, YAML.
add_library(${PROJECT_NAME}_common STATIC
  src/common/format.cpp
  src/common/names.cpp
  src/common/params.cpp
  src/common/staleness.cpp
  src/common/tones.cpp
  src/common/yaml.cpp
)
set_target_properties(${PROJECT_NAME}_common PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}_common PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
ament_target_dependencies(${PROJECT_NAME}_common diagnostic_msgs dharma_interfaces)

# The RViz panels (one plugin library).
set(CMAKE_AUTOMOC ON)
set(PANEL_SOURCES
  src/cmd_vel_widget.cpp
  src/compat.cpp
  src/control_panel.cpp
  src/mission/goal_box.cpp
  src/mission/navigation_box.cpp
  src/mission/route_box.cpp
  src/ros_panel.cpp
  src/safety_panel.cpp
  src/status_panel.cpp
  src/tag_panel.cpp
  src/tuning/param_editor.cpp
  src/tuning/param_form.cpp
  src/tuning/param_loader.cpp
  src/tuning/param_yaml.cpp
  src/tuning/wheel_guard.cpp
  src/tuning_panel.cpp
)
# Headers with Q_OBJECT are listed so AUTOMOC finds them.
file(GLOB_RECURSE PANEL_HEADERS include/dharma_rviz/*.hpp)
add_library(${PROJECT_NAME} SHARED ${PANEL_SOURCES} ${PANEL_HEADERS})
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}
  dharma_interfaces
  diagnostic_msgs
  geometry_msgs
  pluginlib
  rcl_interfaces
  rclcpp
  rviz_common
  sensor_msgs
  std_msgs
  std_srvs
)
target_link_libraries(${PROJECT_NAME} ${PROJECT_NAME}_common Qt5::Widgets)

pluginlib_export_plugin_description_file(rviz_common plugin_description.xml)

install(
  TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_common test/test_common.cpp)
  target_link_libraries(test_common ${PROJECT_NAME}_common)
  # The layout rviz/robot.rviz (installed as is), read as text.
  ament_add_gtest(test_layout test/test_layout.cpp)
  target_compile_definitions(test_layout PRIVATE
    DHARMA_RVIZ_LAYOUT="${CMAKE_CURRENT_SOURCE_DIR}/rviz/robot.rviz")
  # The gtest sources ament builds from gtest_vendor use uintptr_t / uint64_t without
  # including <cstdint>, which GCC 15's standard headers no longer pull in: add the include to
  # those targets (a precompiled header, CMake >= 3.16) instead of a global -include flag.
  foreach(gtest_target gtest gtest_main)
    if(TARGET ${gtest_target} AND NOT CMAKE_VERSION VERSION_LESS 3.16)
      get_target_property(gtest_imported ${gtest_target} IMPORTED)
      if(NOT gtest_imported)  # built here from source, not a system library
        target_precompile_headers(${gtest_target} PRIVATE <cstdint>)
      endif()
    endif()
  endforeach()
  # Panels in-process: offscreen Qt, a fake server node, real service calls.
  foreach(test_name test_mission test_panels test_tuning)
    ament_add_gtest(${test_name} test/${test_name}.cpp TIMEOUT 120)
    target_link_libraries(${test_name} ${PROJECT_NAME})
  endforeach()
  # The installed plugin, loaded through pluginlib as RViz does.
  ament_add_gtest(test_plugins test/test_plugins.cpp TIMEOUT 60
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX})
  ament_target_dependencies(test_plugins pluginlib rclcpp rviz_common)
  target_link_libraries(test_plugins Qt5::Widgets)
endif()

ament_package()
