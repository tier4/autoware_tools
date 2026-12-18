cmake_minimum_required(VERSION 3.14)
project(autoware_image_overlay_rviz_plugin)

find_package(autoware_cmake REQUIRED)
autoware_package()

find_package(Qt5 REQUIRED Core Widgets)
set(QT_LIBRARIES Qt5::Widgets)
set(CMAKE_AUTOMOC ON)
set(CMAKE_INCLUDE_CURRENT_DIR ON)
add_definitions(-DQT_NO_KEYWORDS)

find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBAV REQUIRED IMPORTED_TARGET libavcodec libavutil libswscale)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d)

# Decoding and conversion, without ROS, so that they can be tested on their own.
add_library(${PROJECT_NAME}_decoding STATIC
  src/ffmpeg_decoder.cpp
  src/frame_worker.cpp
  src/image_conversion.cpp
  src/rectifier.cpp
)
set_target_properties(${PROJECT_NAME}_decoding PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}_decoding PUBLIC src)
target_include_directories(${PROJECT_NAME}_decoding SYSTEM PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME}_decoding PUBLIC
  PkgConfig::LIBAV
  ${OpenCV_LIBRARIES}
  ${QT_LIBRARIES}
)

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/image_overlay_display.cpp
)
target_link_libraries(${PROJECT_NAME}
  ${PROJECT_NAME}_decoding
  ${QT_LIBRARIES}
)

pluginlib_export_plugin_description_file(rviz_common plugins/plugin_description.xml)

if(BUILD_TESTING)
  foreach(test_name test_ffmpeg_decoder test_image_conversion test_frame_worker test_rectifier)
    ament_add_gtest(${test_name} test/${test_name}.cpp)
    target_link_libraries(${test_name} ${PROJECT_NAME}_decoding)
  endforeach()
endif()

ament_auto_package(
  INSTALL_TO_SHARE
  plugins
)
