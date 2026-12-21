cmake_minimum_required(VERSION 3.14)
project(autoware_planning_factor_overlay_rviz_plugin)

find_package(autoware_cmake REQUIRED)
autoware_package()

find_package(Qt5 REQUIRED Core Widgets)
set(QT_LIBRARIES Qt5::Widgets)
set(CMAKE_AUTOMOC ON)
set(CMAKE_INCLUDE_CURRENT_DIR ON)
add_definitions(-DQT_NO_KEYWORDS)

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/planning_factor.cpp
  src/factor_painter.cpp
  src/planning_factor_overlay_display.cpp
)

target_link_libraries(${PROJECT_NAME}
  ${QT_LIBRARIES}
)

pluginlib_export_plugin_description_file(rviz_common plugins/plugin_description.xml)

if(BUILD_TESTING)
  ament_auto_add_gtest(test_planning_factor
    test/test_planning_factor.cpp
    src/planning_factor.cpp
  )
  target_include_directories(test_planning_factor PRIVATE src)

  ament_auto_add_gtest(test_factor_painter
    test/test_factor_painter.cpp
    src/factor_painter.cpp
  )
  target_include_directories(test_factor_painter PRIVATE src)
  target_link_libraries(test_factor_painter ${QT_LIBRARIES})
endif()

ament_auto_package(
  INSTALL_TO_SHARE
  plugins
)
