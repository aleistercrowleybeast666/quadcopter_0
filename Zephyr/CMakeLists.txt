cmake_minimum_required(VERSION 3.20)
list(APPEND BOARD_ROOT "${CMAKE_CURRENT_SOURCE_DIR}")
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(nano_v1_bench C)

if(NOT CONFIG_BOARD_NANO_V1_R1)
    message(FATAL_ERROR "This bench application requires nano_v1_r1")
endif()

target_include_directories(app PRIVATE
    ../BSP/Board ../Drivers/ICM42688 ../Drivers/BMP390 ../Modules/Math ../Modules/Navigation
    ../Modules/Sensors ../Modules/Communication)
target_sources(app PRIVATE
    src/main.c ../Drivers/BMP390/bmp390.c
    ../BSP/Board/board.c ../Drivers/ICM42688/icm42688.c
    ../Modules/Sensors/flow.c ../Modules/Communication/wire.c
    ../Modules/Math/nano_math.c ../Modules/Navigation/attitude.c)
target_compile_options(app PRIVATE -Wall -Werror -Wdouble-promotion)
