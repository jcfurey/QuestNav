cmake_minimum_required(VERSION 3.20)
project(questnav_ros2 C)
find_package(CycloneDDS 11 REQUIRED)
# idlc runs on the build host, including when cross-compiling for Android.
find_program(HOST_IDLC idlc REQUIRED NO_CMAKE_FIND_ROOT_PATH)
add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/Odometry.c ${CMAKE_CURRENT_BINARY_DIR}/Odometry.h
  COMMAND ${HOST_IDLC} -o ${CMAKE_CURRENT_BINARY_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/Odometry.idl
  DEPENDS Odometry.idl VERBATIM)
add_library(questnav_ros2 SHARED publisher.c ${CMAKE_CURRENT_BINARY_DIR}/Odometry.c)
target_include_directories(questnav_ros2 PRIVATE ${CMAKE_CURRENT_BINARY_DIR})
target_link_libraries(questnav_ros2 PRIVATE CycloneDDS::ddsc m)
if(ANDROID)
  target_link_options(questnav_ros2 PRIVATE -Wl,-z,max-page-size=16384 -Wl,--exclude-libs,ALL)
endif()
