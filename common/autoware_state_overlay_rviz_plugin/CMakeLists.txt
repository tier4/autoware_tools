cmake_minimum_required(VERSION 3.14)
project(autoware_state_overlay_rviz_plugin)

find_package(autoware_cmake REQUIRED)
autoware_package()

find_package(Qt5 REQUIRED Core Widgets)
set(QT_LIBRARIES Qt5::Widgets)
set(CMAKE_AUTOMOC ON)
set(CMAKE_INCLUDE_CURRENT_DIR ON)
add_definitions(-DQT_NO_KEYWORDS)

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/css_width.cpp
  src/integer_field_reader.cpp
  src/state_indicator.cpp
  src/state_list_painter.cpp
  src/autoware_state_overlay_display.cpp
)

target_link_libraries(${PROJECT_NAME}
  ${QT_LIBRARIES}
)

pluginlib_export_plugin_description_file(rviz_common plugins/plugin_description.xml)

if(BUILD_TESTING)
  find_package(std_msgs REQUIRED)

  ament_auto_add_gtest(test_state_indicator
    test/test_state_indicator.cpp
    src/state_indicator.cpp
  )
  target_include_directories(test_state_indicator PRIVATE src)
  target_link_libraries(test_state_indicator ${QT_LIBRARIES})

  ament_auto_add_gtest(test_css_width
    test/test_css_width.cpp
    src/css_width.cpp
  )
  target_include_directories(test_css_width PRIVATE src)

  ament_auto_add_gtest(test_integer_field_reader
    test/test_integer_field_reader.cpp
    src/integer_field_reader.cpp
  )
  target_include_directories(test_integer_field_reader PRIVATE src)
  ament_target_dependencies(test_integer_field_reader std_msgs)

  ament_auto_add_gtest(test_state_list_painter
    test/test_state_list_painter.cpp
    src/state_list_painter.cpp
  )
  target_include_directories(test_state_list_painter PRIVATE src)
  target_link_libraries(test_state_list_painter ${QT_LIBRARIES})
endif()

ament_auto_package(
  INSTALL_TO_SHARE
  plugins
)
