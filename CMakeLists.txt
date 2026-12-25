cmake_minimum_required(VERSION 3.20)

# Project metadata
project(vd-kernel
    VERSION 1.0.0
    DESCRIPTION "Vehicle Dynamics Kernel for UConn Formula SAE"
    LANGUAGES CXX
)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

set(CMAKE_INTERPROCEDURAL_OPTIMIZATION_RELEASE ON)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

add_executable(${PROJECT_NAME}
    src/main.cpp
    src/config.cpp
    src/processing.cpp
    src/inverter.cpp
    src/tires.cpp
    src/dynamics.cpp
    src/sensors.cpp
    src/plant.cpp
    src/pid.cpp
    src/sim.cpp
)

target_include_directories(${PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic -Wno-unused-parameter -Wno-unused-variable -Wno-unused-but-set-variable)