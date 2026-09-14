cmake_minimum_required(VERSION 3.16)
project(rs03_protocol_tool VERSION 2.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC OFF)
set(CMAKE_AUTORCC OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(Qt5 REQUIRED COMPONENTS Core Widgets)

set(CONTROLCAN_LIBRARY
    "${CMAKE_CURRENT_SOURCE_DIR}/lib/x86_64/libcontrolcan.so"
    CACHE FILEPATH "Path to the vendor libcontrolcan.so")

if(NOT EXISTS "${CONTROLCAN_LIBRARY}")
  message(FATAL_ERROR "libcontrolcan.so not found: ${CONTROLCAN_LIBRARY}")
endif()

add_executable(rs03_protocol_tool
  src/main.cpp
  src/MainWindow.h
  src/MainWindow.cpp
  src/CanConfig.h
  src/CanConfig.cpp
  src/RobotConfig.h
  src/RobotConfig.cpp
  src/MotorModel.h
  src/MotorModel.cpp
  src/CanAdapter.h
  src/CanAdapter.cpp
  src/RS03Protocol.h
  src/RS03Protocol.cpp
  src/RS03Parameter.h
  src/RS03Parameter.cpp
  src/ParameterWindow.h
  src/ParameterWindow.cpp
  src/BatchGainWindow.h
  src/BatchGainWindow.cpp
  src/CanWorker.h
  src/CanWorker.cpp
)

target_include_directories(rs03_protocol_tool PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
  "${CMAKE_CURRENT_SOURCE_DIR}/src"
)

target_compile_options(rs03_protocol_tool PRIVATE
  -Wall -Wextra -Wpedantic
)

target_link_libraries(rs03_protocol_tool PRIVATE
  Qt5::Core
  Qt5::Widgets
  "${CONTROLCAN_LIBRARY}"
  pthread
  dl
)

set_target_properties(rs03_protocol_tool PROPERTIES
  BUILD_RPATH "$ORIGIN"
  INSTALL_RPATH "$ORIGIN"
)

add_custom_command(TARGET rs03_protocol_tool POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E copy_if_different
          "${CONTROLCAN_LIBRARY}"
          "$<TARGET_FILE_DIR:rs03_protocol_tool>/libcontrolcan.so"
  COMMAND ${CMAKE_COMMAND} -E make_directory
          "$<TARGET_FILE_DIR:rs03_protocol_tool>/config"
  COMMAND ${CMAKE_COMMAND} -E copy_if_different
          "${CMAKE_CURRENT_SOURCE_DIR}/config/can_config.json"
          "$<TARGET_FILE_DIR:rs03_protocol_tool>/config/can_config.json"
  COMMAND ${CMAKE_COMMAND} -E make_directory
          "$<TARGET_FILE_DIR:rs03_protocol_tool>/config/robots"
  COMMAND ${CMAKE_COMMAND} -E copy_directory
          "${CMAKE_CURRENT_SOURCE_DIR}/config/robots"
          "$<TARGET_FILE_DIR:rs03_protocol_tool>/config/robots"
)

install(TARGETS rs03_protocol_tool RUNTIME DESTINATION bin)
install(FILES "${CONTROLCAN_LIBRARY}" DESTINATION bin)
install(FILES config/can_config.json DESTINATION bin/config)
install(DIRECTORY config/robots/ DESTINATION bin/config/robots)
