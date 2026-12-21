cmake_minimum_required(VERSION 3.14)
project(autoware_line_graph_overlay_rviz_plugin)

find_package(autoware_cmake REQUIRED)
autoware_package()

find_package(Qt5 REQUIRED Core Widgets)
set(QT_LIBRARIES Qt5::Widgets)
set(CMAKE_AUTOMOC ON)
set(CMAKE_INCLUDE_CURRENT_DIR ON)
add_definitions(-DQT_NO_KEYWORDS)

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/message_field_reader.cpp
  src/line_graph_painter.cpp
  src/line_graph_overlay_display.cpp
  src/trajectory_profile.cpp
  src/trajectory_velocity_overlay_display.cpp
)

target_link_libraries(${PROJECT_NAME}
  ${QT_LIBRARIES}
)

pluginlib_export_plugin_description_file(rviz_common plugins/plugin_description.xml)

if(BUILD_TESTING)
  find_package(diagnostic_msgs REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(std_msgs REQUIRED)

  ament_auto_add_gtest(test_message_field_reader
    test/test_message_field_reader.cpp
  )
  target_include_directories(test_message_field_reader PRIVATE src)
  ament_target_dependencies(test_message_field_reader
    diagnostic_msgs
    geometry_msgs
    std_msgs
  )

  ament_auto_add_gtest(test_rate_of_change
    test/test_rate_of_change.cpp
  )
  target_include_directories(test_rate_of_change PRIVATE src)

  ament_auto_add_gtest(test_line_graph_painter
    test/test_line_graph_painter.cpp
    src/line_graph_painter.cpp
  )
  target_include_directories(test_line_graph_painter PRIVATE src)
  target_link_libraries(test_line_graph_painter ${QT_LIBRARIES})

  ament_auto_add_gtest(test_trajectory_profile
    test/test_trajectory_profile.cpp
    src/trajectory_profile.cpp
  )
  target_include_directories(test_trajectory_profile PRIVATE src)
  target_link_libraries(test_trajectory_profile ${QT_LIBRARIES})
endif()

ament_auto_package(
  INSTALL_TO_SHARE
  plugins
)
