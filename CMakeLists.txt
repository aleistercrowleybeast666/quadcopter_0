cmake_minimum_required(VERSION 3.20)
project(NanoV1 VERSION 0.2.0 LANGUAGES C)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

add_library(nano_core STATIC
    Application/app.c BSP/Board/board.c BSP/Port/motor_pwm.c BSP/Configuration/flight_profile.c
    Modules/Math/nano_math.c Modules/Navigation/attitude.c
    Modules/FlightControl/flight_control.c Modules/Safety/safety.c Modules/Sensors/imu_filter.c
    Modules/Sensors/flow.c
    Modules/Diagnostics/diagnostics.c Drivers/ICM42688/icm42688.c Drivers/ICM42688/icm_acquisition.c
    Modules/Communication/protocol.c Modules/Communication/wire.c
    Modules/Storage/parameters.c Modules/Storage/flight_log.c Modules/Storage/nor_storage.c
    Modules/Communication/sx1281.c Modules/Communication/service.c Modules/Storage/w25q.c
    Modules/MotorControl/motor_capture.c Modules/MotorControl/motor_feedback.c
    Modules/MotorControl/motor_sampling.c Modules/MotorControl/ripple.c BSP/Configuration/motor_profile.c
    BSP/Configuration/ripple_profile.c)
target_include_directories(nano_core PUBLIC
    . Application BSP/Board BSP/Port BSP/Configuration Drivers/ICM42688 Modules/Math
    Modules/Navigation Modules/FlightControl Modules/Safety Modules/Sensors
    Modules/Diagnostics Modules/Communication Modules/Storage Modules/MotorControl)
target_compile_options(nano_core PRIVATE -Wall -Wextra -Wpedantic -Werror -Wdouble-promotion)
target_compile_definitions(nano_core PRIVATE
    NANO_FW_MAJOR=${PROJECT_VERSION_MAJOR} NANO_FW_MINOR=${PROJECT_VERSION_MINOR} NANO_FW_PATCH=${PROJECT_VERSION_PATCH})
target_link_libraries(nano_core PUBLIC m)

if(CMAKE_CROSSCOMPILING)
    include(cmake/arm_target.cmake)
else()
    include(CTest)
    if(BUILD_TESTING)
        function(nano_test name file)
            add_executable(${name} "${file}")
            target_compile_options(${name} PRIVATE -Wall -Wextra -Werror -UNDEBUG)
            target_link_libraries(${name} PRIVATE nano_core)
            add_test(NAME ${name} COMMAND ${name})
        endfunction()
        nano_test(test_flight Tests/Unit/test_flight.c)
        nano_test(test_diagnostics Tests/Unit/test_diagnostics.c)
        nano_test(test_motor_pool Tests/Unit/test_motor_pool.c)
        target_sources(test_motor_pool PRIVATE BSP/Port/motor_pool.c)
        nano_test(test_imu Tests/Unit/test_imu.c)
        nano_test(test_bmp390 Tests/Unit/test_bmp390.c)
        target_sources(test_bmp390 PRIVATE Drivers/BMP390/bmp390.c)
        target_include_directories(test_bmp390 PRIVATE Drivers/BMP390)
        target_compile_options(test_bmp390 PRIVATE -Wdouble-promotion)
        nano_test(test_flow Tests/Unit/test_flow.c)
        nano_test(test_services Tests/Unit/test_services.c)
        nano_test(test_devices Tests/Unit/test_services_devices.c)
        nano_test(test_capture Tests/Unit/test_capture.c)
        nano_test(test_ripple Tests/Unit/test_ripple.c)
        nano_test(test_motors Tests/Unit/test_motors.c)
        nano_test(test_pwm Tests/Unit/test_pwm.c)
        nano_test(test_app Tests/Integration/test_app.c)
        nano_test(flight_sil Tests/SIL/flight_sil.c)
        nano_test(motor_sil Tests/SIL/motor_sil.c)
        find_package(Python3 REQUIRED COMPONENTS Interpreter)
        add_test(NAME motor_fft COMMAND "${Python3_EXECUTABLE}"
            "${CMAKE_CURRENT_SOURCE_DIR}/Tests/Integration/test_motor_fft.py" "$<TARGET_FILE:test_capture>")
        add_test(NAME services_csv COMMAND "${Python3_EXECUTABLE}"
            "${CMAKE_CURRENT_SOURCE_DIR}/Tests/Integration/test_services_csv.py"
            "$<TARGET_FILE:test_services>" "${CMAKE_CURRENT_SOURCE_DIR}/Tools/log_to_csv.py")
    endif()
endif()
