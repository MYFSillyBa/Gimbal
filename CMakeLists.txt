cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME Gimbal)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

# BEGIN CMakeDapLink managed folders
# target: ${CMAKE_PROJECT_NAME}
# folder: APP
# folder: BSP
# folder: Core
# folder: Task
# selection: explicit
# selected-file: APP/app_DBUS.c
# selected-file: APP/app_DBUS.h
# selected-file: APP/app_Filter.c
# selected-file: APP/app_Filter.h
# selected-file: APP/app_IMU.c
# selected-file: APP/app_IMU.h
# selected-file: APP/app_Kalman.c
# selected-file: APP/app_Kalman.h
# selected-file: APP/app_PC.c
# selected-file: APP/app_PC.h
# selected-file: APP/app_PID.c
# selected-file: APP/app_PID.h
# selected-file: APP/struct_typedef.h
# selected-file: APP/robot_config.h
# selected-file: APP/Vofa.c
# selected-file: APP/Vofa.h
# selected-file: BSP/BSP_FDCAN.c
# selected-file: BSP/BSP_FDCAN.h
# selected-file: BSP/bsp_uart.c
# selected-file: BSP/bsp_uart.h
# selected-file: BSP/BSP_VT03.c
# selected-file: BSP/BSP_VT03.h
# selected-file: Task/ChassisTask.c
# selected-file: Task/ChassisTask.h
# selected-file: Task/GimbalTask.c
# selected-file: Task/GimbalTask.h
# selected-file: Task/MainControlTask.c
# selected-file: Task/MainControlTask.h
# selected-file: Task/PowerTask.c
# selected-file: Task/PowerTask.h
# selected-file: Task/ShooterTask.c
# selected-file: Task/ShooterTask.h
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/APP/app_DBUS.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/APP/app_DBUS.h"
    "${CMAKE_CURRENT_SOURCE_DIR}/APP/app_Filter.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/APP/app_Filter.h"
    "${CMAKE_CURRENT_SOURCE_DIR}/APP/app_IMU.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/APP/app_IMU.h"
    "${CMAKE_CURRENT_SOURCE_DIR}/APP/app_Kalman.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/APP/app_Kalman.h"
    "${CMAKE_CURRENT_SOURCE_DIR}/APP/app_PC.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/APP/app_PC.h"
    "${CMAKE_CURRENT_SOURCE_DIR}/APP/app_PID.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/APP/app_PID.h"
    "${CMAKE_CURRENT_SOURCE_DIR}/APP/struct_typedef.h"
    "${CMAKE_CURRENT_SOURCE_DIR}/APP/robot_config.h"
    "${CMAKE_CURRENT_SOURCE_DIR}/APP/Vofa.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/APP/Vofa.h"
    "${CMAKE_CURRENT_SOURCE_DIR}/BSP/BSP_FDCAN.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/BSP/BSP_FDCAN.h"
    "${CMAKE_CURRENT_SOURCE_DIR}/BSP/bsp_uart.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/BSP/bsp_uart.h"
    "${CMAKE_CURRENT_SOURCE_DIR}/BSP/BSP_VT03.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/BSP/BSP_VT03.h"
    "${CMAKE_CURRENT_SOURCE_DIR}/Task/ChassisTask.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Task/ChassisTask.h"
    "${CMAKE_CURRENT_SOURCE_DIR}/Task/GimbalTask.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Task/GimbalTask.h"
    "${CMAKE_CURRENT_SOURCE_DIR}/Task/MainControlTask.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Task/MainControlTask.h"
    "${CMAKE_CURRENT_SOURCE_DIR}/Task/PowerTask.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Task/PowerTask.h"
    "${CMAKE_CURRENT_SOURCE_DIR}/Task/ShooterTask.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Task/ShooterTask.h"
)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/APP"
    "${CMAKE_CURRENT_SOURCE_DIR}/BSP"
    "${CMAKE_CURRENT_SOURCE_DIR}/Task"
)
# END CMakeDapLink managed folders
