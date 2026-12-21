cmake_minimum_required(VERSION 3.14)
project(autoware_event_log_overlay_rviz_plugin)

find_package(autoware_cmake REQUIRED)
autoware_package()

find_package(Qt5 REQUIRED Core Widgets)
set(QT_LIBRARIES Qt5::Widgets)
set(CMAKE_AUTOMOC ON)
set(CMAKE_INCLUDE_CURRENT_DIR ON)
add_definitions(-DQT_NO_KEYWORDS)

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/event_log.cpp
  src/flag_reader.cpp
  src/event_log_painter.cpp
  src/event_log_overlay_display.cpp
)

target_link_libraries(${PROJECT_NAME}
  ${QT_LIBRARIES}
)

pluginlib_export_plugin_description_file(rviz_common plugins/plugin_description.xml)

if(BUILD_TESTING)
  find_package(std_msgs REQUIRED)

  ament_auto_add_gtest(test_event_log
    test/test_event_log.cpp
    src/event_log.cpp
  )
  target_include_directories(test_event_log PRIVATE src)

  ament_auto_add_gtest(test_flag_reader
    test/test_flag_reader.cpp
    src/flag_reader.cpp
  )
  target_include_directories(test_flag_reader PRIVATE src)
  ament_target_dependencies(test_flag_reader std_msgs)

  ament_auto_add_gtest(test_event_log_painter
    test/test_event_log_painter.cpp
    src/event_log_painter.cpp
    src/event_log.cpp
  )
  target_include_directories(test_event_log_painter PRIVATE src)
  target_link_libraries(test_event_log_painter ${QT_LIBRARIES})
endif()

ament_auto_package(
  INSTALL_TO_SHARE
  plugins
)
