cmake_minimum_required(VERSION 3.16)
project(hotdog_core VERSION 0.3.0 LANGUAGES CXX)

# Hotdog 의 C++ 부분: 층 지도, 경로 탐색, 경로 따라가기, 임무 상태기계, 정찰 드론의 비행 계획과 보고, 물대포의 물 구슬.
# ROS 나 MuJoCo 에 기대지 않는 순수 C++17 라이브러리이고, 파이썬(ctypes)과 ROS 2 노드가 함께 쓴다.

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

add_library(hotdog_core SHARED
  src/grid_map.cpp
  src/planner.cpp
  src/follower.cpp
  src/mission.cpp
  src/scout.cpp
  src/water.cpp
  src/c_api.cpp
)
target_include_directories(hotdog_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_options(hotdog_core PRIVATE -Wall -Wextra -Wpedantic)
set_target_properties(hotdog_core PROPERTIES CXX_VISIBILITY_PRESET hidden)

option(HOTDOG_BUILD_TESTS "Build unit tests" ON)
if(HOTDOG_BUILD_TESTS)
  enable_testing()
  add_executable(test_core tests/test_core.cpp)
  target_link_libraries(test_core PRIVATE hotdog_core)
  target_compile_options(test_core PRIVATE -Wall -Wextra)
  add_test(NAME core COMMAND test_core)
endif()
