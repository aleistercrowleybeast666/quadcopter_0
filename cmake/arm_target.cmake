enable_language(ASM)
set(kernel_dir "${PROJECT_SOURCE_DIR}/Middlewares/FreeRTOS")
set(port_dir "${kernel_dir}/portable/GCC/ARM_CM4F")
set(device_dir "${PROJECT_SOURCE_DIR}/Drivers/CMSIS/Device")
set(linker_script "${PROJECT_SOURCE_DIR}/Core/stm32g474ce.ld")
add_library(nano_rtos STATIC
    "${kernel_dir}/tasks.c" "${kernel_dir}/queue.c" "${kernel_dir}/list.c" "${port_dir}/port.c")
target_include_directories(nano_rtos PUBLIC "${kernel_dir}/include" "${port_dir}" "${PROJECT_SOURCE_DIR}/BSP/Port")

add_executable(nano_v1.elf Core/main.c BSP/Port/platform.c BSP/Port/motor_worker.c BSP/Port/motor_pool.c
    BSP/Port/log_worker.c
    "${device_dir}/startup_stm32g474xx.s" "${device_dir}/system_stm32g4xx.c")
target_compile_definitions(nano_v1.elf PRIVATE STM32G474xx USER_VECT_TAB_ADDRESS)
target_include_directories(nano_v1.elf PRIVATE "${PROJECT_SOURCE_DIR}"
    "${PROJECT_SOURCE_DIR}/Drivers/CMSIS/Core" "${device_dir}")
target_link_libraries(nano_v1.elf PRIVATE nano_core nano_rtos m)
target_link_options(nano_v1.elf PRIVATE -nostartfiles "--specs=nano.specs" "--specs=nosys.specs"
    "-T${linker_script}" -Wl,--gc-sections -Wl,--print-memory-usage
    "-Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/nano_v1.map")
set_property(TARGET nano_v1.elf APPEND PROPERTY LINK_DEPENDS "${linker_script}")
find_program(nano_size arm-none-eabi-size REQUIRED)
find_program(nano_objcopy arm-none-eabi-objcopy REQUIRED)
add_custom_command(TARGET nano_v1.elf POST_BUILD
    COMMAND "${nano_size}" "$<TARGET_FILE:nano_v1.elf>"
    COMMAND "${nano_objcopy}" -O binary "$<TARGET_FILE:nano_v1.elf>" "${CMAKE_CURRENT_BINARY_DIR}/nano_v1.bin"
    VERBATIM)
