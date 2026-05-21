cmake_minimum_required(VERSION 3.16)
project(StewartSim VERSION 1.0 LANGUAGES CXX)

# C++17 standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Compiler warnings
if(MSVC)
    add_compile_options(/W4)
else()
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Source files
set(SOURCES
    main.cpp
    actuator/MotorDriver.cpp
    actuator/ActuatorState.cpp
    geometry/Geometry.cpp
    geometry/Kinematics.cpp
    platform/StewartPlatform.cpp
    platform/SafetyMonitor.cpp
)

# Header files (optional — for IDE visibility)
set(HEADERS
    math/Math.h
    geometry/Geometry.h
    geometry/Kinematics.h
    actuator/MotorDriver.h
    actuator/ActuatorState.h
    control/PDController.h
    platform/StewartPlatform.h
    platform/SafetyMonitor.h
)

# Executable
add_executable(StewartSim ${SOURCES} ${HEADERS})

# Include directory — project root so includes work as "folder/File.h"
target_include_directories(StewartSim PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})

# Platform-specific math library
if(UNIX)
    target_link_libraries(StewartSim PRIVATE m)
endif()