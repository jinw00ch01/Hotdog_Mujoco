cmake_minimum_required(VERSION 3.16)
project(hotdog_hud)

find_package(ament_cmake REQUIRED)

# 파이썬 프로그램 하나와 웹 파일들이다. 표준 라이브러리와 rclpy 만 쓴다 (시스템 파이썬으로 돈다).
install(PROGRAMS hotdog_hud/hud_node.py DESTINATION lib/${PROJECT_NAME} RENAME hud)
install(DIRECTORY web DESTINATION share/${PROJECT_NAME})

ament_package()
