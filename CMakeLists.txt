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
set(CMAKE_PROJECT_NAME 2027_darts)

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
    BSP/Src/BSP_Can.c
    Tasks/Src/Task_CanReceive.c
    Tasks/Src/Task_CanSend.c
    Tasks/Src/Task_RobotControl.c
    Devices/Src/G6220_Motor.c
    Applications/Src/Reload.c
    Applications/Src/Draw.c
    Applications/Src/Aiming.c
    Applications/Src/Shoot.c
    Devices/Src/Servo.c
    Devices/Src/M6020_Motor.c
    Algorithms/Src/kalman_filter.c
    Algorithms/Src/pid.c
    Algorithms/Src/FuzzyPID.c
    BSP/Src/BSP_Delay.c
    Devices/Src/M2006_Motor.c
    Devices/Src/M3508_Motor.c
    Devices/Src/DJI_VT13.c
    BSP/Src/BSP_Usart.c
    Devices/Src/SBUS.c
    Devices/Src/Collision.c
    Tasks/Src/Task_CommunicateWithPC.c
    Protocol/Src/Protocol_UpperComputer.c
    Protocol/Src/CRC.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    ${CMAKE_CURRENT_SOURCE_DIR}/Tasks/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/Devices/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/BSP/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/Applications/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/Algorithms/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/Protocol/Inc
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
    ARM_MATH_CM4
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
