cmake_minimum_required(VERSION 3.20)
project(vdkernel LANGUAGES CXX)

set(CMAKE_INTERPROCEDURAL_OPTIMIZATION_RELEASE ON)

if (CMAKE_VERSION VERSION_LESS 3.18)
    set(DEV_MODULE Development)
else()
    set(DEV_MODULE Development.Module)
endif()

set(Python_FIND_VIRTUALENV FIRST)
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(Python 3.14 COMPONENTS Interpreter ${DEV_MODULE} REQUIRED)

if (NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Choose the type of build." FORCE)
    set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS "Debug" "Release" "MinSizeRel" "RelWithDebInfo")
endif()

# Detect the installed nanobind package and import it into CMake
execute_process(
    COMMAND "${Python_EXECUTABLE}" -m nanobind --cmake_dir
    OUTPUT_STRIP_TRAILING_WHITESPACE OUTPUT_VARIABLE nanobind_ROOT
)

find_package(nanobind CONFIG REQUIRED)

# python lib

add_library(vdlib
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

target_include_directories(vdlib PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_compile_options(vdlib PUBLIC -Wall -Wextra -Wpedantic -Wno-unused-parameter -Wno-unused-variable -Wno-unused-but-set-variable)

# standalone exe

add_executable(vdexe
    app/main.cpp
)

target_link_libraries(vdexe PRIVATE vdlib)

# nanobind

set_target_properties(vdlib PROPERTIES POSITION_INDEPENDENT_CODE ON)
nanobind_add_module(pyvdlib NOMINSIZE src/bindings.cpp)
target_link_libraries(pyvdlib PRIVATE vdlib)

if(MINGW)
    target_link_options(vdlib PRIVATE -static-libgcc -static-libstdc++ -static)
endif()