cmake_minimum_required(VERSION 3.16)
project(perception_slam LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(SLAM_BUILD_TESTS "Build the core unit tests" ON)
# MISRA-aligned compiler warnings as errors for the core and wrapper (used in CI).
option(SLAM_STRICT_WARNINGS "Strict warnings as errors for slam_core and the Gazebo wrapper" OFF)
# AUTO builds the Gazebo wrapper when Gazebo Harmonic is found, ON requires it.
set(SLAM_BUILD_GAZEBO AUTO CACHE STRING "Build the Gazebo wrapper (ON/OFF/AUTO)")
# Runtime checks (used in CI), e.g. -DSLAM_SANITIZE=address,undefined. Also turns
# on libstdc++ assertions (bounds-checked operator[], front(), back(), ...).
set(SLAM_SANITIZE "" CACHE STRING "Comma-separated -fsanitize= list for all targets, empty for none")

if(SLAM_SANITIZE)
  add_compile_options(-fsanitize=${SLAM_SANITIZE} -fno-sanitize-recover=all
                      -fno-omit-frame-pointer -g)
  add_link_options(-fsanitize=${SLAM_SANITIZE})
  add_compile_definitions(_GLIBCXX_ASSERTIONS)
  message(STATUS "Sanitizers: ${SLAM_SANITIZE}")
endif()

find_package(OpenCV REQUIRED)

# --- core: the SLAM pipeline, depends only on OpenCV ---------------------------
add_library(slam_core
  core/src/eval.cpp
  core/src/features.cpp
  core/src/geometry.cpp
  core/src/image.cpp
  core/src/pipeline.cpp
)
target_include_directories(slam_core PUBLIC core/include)
target_link_libraries(slam_core PUBLIC ${OpenCV_LIBS})
set(SLAM_WARNINGS -Wall -Wextra)
if(SLAM_STRICT_WARNINGS)
  list(APPEND SLAM_WARNINGS -Wpedantic -Wconversion -Wsign-conversion -Wshadow -Wold-style-cast
       -Wcast-qual -Wuseless-cast -Wnull-dereference -Wdouble-promotion -Wimplicit-fallthrough
       -Werror)
  if(NOT CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    list(REMOVE_ITEM SLAM_WARNINGS -Wuseless-cast)  # GCC only
  endif()
endif()
target_compile_options(slam_core PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:${SLAM_WARNINGS}>)

add_executable(slam_frames core/app/slam_frames.cpp)
target_link_libraries(slam_frames PRIVATE slam_core)
target_compile_options(slam_frames PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:${SLAM_WARNINGS}>)

# --- gazebo: wrapper that feeds Gazebo sensor streams into the core ------------
if(NOT SLAM_BUILD_GAZEBO STREQUAL "OFF")
  if(SLAM_BUILD_GAZEBO STREQUAL "ON")
    set(_gz_required REQUIRED)
  endif()
  find_package(gz-transport13 QUIET ${_gz_required})
  find_package(gz-msgs10 QUIET ${_gz_required})
  if(gz-transport13_FOUND AND gz-msgs10_FOUND)
    add_executable(gz_slam gazebo/gz_slam.cpp gazebo/gz_bridge.cpp)
    target_link_libraries(gz_slam PRIVATE
      slam_core gz-transport13::gz-transport13 gz-msgs10::gz-msgs10)
    target_compile_options(gz_slam PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:${SLAM_WARNINGS}>)
    target_compile_definitions(gz_slam PRIVATE
      SLAM_DEFAULT_WORLD="${CMAKE_CURRENT_SOURCE_DIR}/../sim/worlds/slam_world.sdf")
    message(STATUS "Gazebo wrapper: enabled")
  else()
    message(STATUS "Gazebo wrapper: disabled (gz-transport13 / gz-msgs10 not found)")
  endif()
endif()

# --- tests ---------------------------------------------------------------------
if(SLAM_BUILD_TESTS)
  enable_testing()
  # Pinned and built from source: a system GoogleTest (e.g. conda's) may be
  # built against a different C++ runtime and crash at startup.
  include(FetchContent)
  FetchContent_Declare(googletest
    URL https://github.com/google/googletest/archive/refs/tags/v1.15.2.tar.gz
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
  set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
  FetchContent_MakeAvailable(googletest)
  add_executable(slam_tests tests/test_core.cpp)
  target_link_libraries(slam_tests PRIVATE slam_core GTest::gtest_main)
  include(GoogleTest)
  gtest_discover_tests(slam_tests DISCOVERY_MODE PRE_TEST)
endif()
