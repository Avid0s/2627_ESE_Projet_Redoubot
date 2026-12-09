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
set(CMAKE_PROJECT_NAME IOC_Redoubot)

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
    Lowlevel/Servo/servo.c
    Middleware/Gripper/gripper.c
    
    Lowlevel/APDS9960/APDS9960.c
    Lowlevel/tof/tof.c
    Lowlevel/tof_scan/tof_scan.c
    Middleware/tof_app/tof_app.c
    Lowlevel/driver/driver.c
    Lowlevel/encoder/encoder.c
    Middleware/motor/motor.c
    Core/Src/mpu.c
    Core/Src/MPU6050.c
    Core/Src/bq25896.c
    Core/Src/Fuel_Gauge.c
    bsp/bsp.c
    bsp/IO/bsp_io.c
    app/app.c
    app/app_io/app_io.c
    Core/Src/dfplayer.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    Lowlevel/Servo/
    Middleware/Gripper/
    Lowlevel/APDS9960/
    Lowlevel/tof
    Lowlevel/tof_scan
    Middleware/tof_app
    Lowlevel/driver
    Lowlevel/encoder
    Middleware/motor
    bsp/
    bsp/IO/
    app/
    app/app_io/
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
