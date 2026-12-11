cmake_minimum_required(VERSION 3.16)
project(hotdog_mission)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(hotdog_msgs REQUIRED)

# 임무 상태기계는 저장소의 cpp/ 에 있는 hotdog_core 다 (ROS 를 모르는 C++17 라이브러리).
# 같은 소스를 그대로 가져와 노드에 함께 컴파일한다. 파이썬 쪽(ctypes)이 쓰는 것과 같은 코드다.
set(HOTDOG_CORE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../cpp" CACHE PATH "hotdog_core 소스가 있는 곳")
if(NOT EXISTS "${HOTDOG_CORE_DIR}/src/mission.cpp")
  message(FATAL_ERROR "hotdog_core 소스를 찾지 못했습니다: ${HOTDOG_CORE_DIR} (저장소 안에서 빌드하거나 -DHOTDOG_CORE_DIR 로 알려 주세요)")
endif()
add_library(hotdog_core_static STATIC
  ${HOTDOG_CORE_DIR}/src/grid_map.cpp
  ${HOTDOG_CORE_DIR}/src/planner.cpp
  ${HOTDOG_CORE_DIR}/src/follower.cpp
  ${HOTDOG_CORE_DIR}/src/mission.cpp
  ${HOTDOG_CORE_DIR}/src/scout.cpp
)
target_include_directories(hotdog_core_static PUBLIC ${HOTDOG_CORE_DIR}/include)
target_compile_options(hotdog_core_static PRIVATE -Wall -Wextra -Wpedantic)

add_executable(mission_node src/mission_node.cpp)
target_link_libraries(mission_node hotdog_core_static)
target_compile_options(mission_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(mission_node rclcpp geometry_msgs nav_msgs std_msgs hotdog_msgs)

# 정찰 · 배정 노드: 드론의 정찰 판단부(Scout)와 층 나누기(assign_floors)
add_executable(scout_node src/scout_node.cpp)
target_link_libraries(scout_node hotdog_core_static)
target_compile_options(scout_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(scout_node rclcpp nav_msgs std_msgs rosgraph_msgs hotdog_msgs)

install(TARGETS mission_node scout_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
