cmake_minimum_required(VERSION 3.8)
project(gimbal_tracker)

find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

# C 시리얼 인터페이스 공유 라이브러리 빌드
add_library(serial_interface SHARED
  serial_interface/serial_interface.c
)
target_include_directories(serial_interface PUBLIC
  serial_interface/
)

# .so 설치
install(TARGETS serial_interface
  LIBRARY DESTINATION lib
)

# Python 노드 설치
install(PROGRAMS
  gimbal_tracker/tracker_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME tracker_node
)

ament_package()
