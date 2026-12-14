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
    Lowlevel/APDS9960/APDS9960.c
    Lowlevel/tof/tof.c
    Lowlevel/tof_scan/tof_scan.c
    Lowlevel/driver/driver.c
    Lowlevel/encoder/encoder.c
    Lowlevel/mpu6050/mpu.c
    Lowlevel/mpu6050/MPU6050.c
    Lowlevel/bq25896/bq25896.c
    Lowlevel/fuel_gauge/Fuel_Gauge.c
    Lowlevel/dfplayer/dfplayer.c
    bsp/bsp.c
    bsp/IO/bsp_io.c
    bsp/motion/bsp_motion.c
    bsp/power/bsp_power.c
    bsp/sensors/bsp_sensors.c
    app/app.c
    app/app_io/app_io.c
    app/app_motion/app_motion.c
    app/app_power/app_power.c
    app/app_sensors/app_sensors.c
    app/app_test/app_test.c
    Core/Src/stm32g4xx_hal_timebase_tim.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    Lowlevel/Servo/
    Lowlevel/APDS9960/
    Lowlevel/tof/
    Lowlevel/tof_scan/
    Lowlevel/driver/
    Lowlevel/encoder/
    Lowlevel/mpu6050/
    Lowlevel/bq25896/
    Lowlevel/fuel_gauge/
    Lowlevel/dfplayer/
    bsp/
    bsp/IO/
    bsp/motion/
    bsp/power/
    bsp/sensors/
    app/
    app/app_io/
    app/app_motion/
    app/app_power/
    app/app_sensors/
    app/app_test/
    Middlewares/Third_Party/FreeRTOS/Source/include/
    Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F/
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
