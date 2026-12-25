cmake_minimum_required(VERSION 3.16)
project(stm32f4_smartcar LANGUAGES C ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

option(BUILD_HOST_TESTS "Build portable C11 core unit tests for host PC" OFF)
set(FREERTOS_KERNEL_PATH "" CACHE PATH "Path to FreeRTOS-Kernel checkout")

set(CORE_SOURCES
    core/crc8.c
    core/can_protocol.c
    core/pid.c
    core/safety_fsm.c
)

if(BUILD_HOST_TESTS)
    enable_testing()
    add_executable(test_firmware_core
        ${CORE_SOURCES}
        tests/test_firmware_core.c
    )
    target_include_directories(test_firmware_core PRIVATE core)
    target_compile_options(test_firmware_core PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(test_firmware_core PRIVATE m)
    add_test(NAME test_firmware_core COMMAND test_firmware_core)
else()
    if(NOT FREERTOS_KERNEL_PATH OR NOT EXISTS "${FREERTOS_KERNEL_PATH}/tasks.c")
        message(FATAL_ERROR "Set -DFREERTOS_KERNEL_PATH=/path/to/FreeRTOS-Kernel (or -DBUILD_HOST_TESTS=ON)")
    endif()

    set(FREERTOS_PORT_DIR "${FREERTOS_KERNEL_PATH}/portable/GCC/ARM_CM4F")
    set(MCU_FLAGS -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard)

    add_executable(stm32f4_smartcar.elf
        ${CORE_SOURCES}
        target_stm32f4/bsp_stm32f4.c
        target_stm32f4/app_tasks.c
        target_stm32f4/main.c
        target_stm32f4/startup_stm32f407xx.s
        "${FREERTOS_KERNEL_PATH}/tasks.c"
        "${FREERTOS_KERNEL_PATH}/queue.c"
        "${FREERTOS_KERNEL_PATH}/list.c"
        "${FREERTOS_KERNEL_PATH}/timers.c"
        "${FREERTOS_KERNEL_PATH}/portable/MemMang/heap_4.c"
        "${FREERTOS_PORT_DIR}/port.c"
    )
    target_include_directories(stm32f4_smartcar.elf PRIVATE
        core
        target_stm32f4
        "${FREERTOS_KERNEL_PATH}/include"
        "${FREERTOS_PORT_DIR}"
    )
    target_compile_options(stm32f4_smartcar.elf PRIVATE
        ${MCU_FLAGS} -O2 -ffunction-sections -fdata-sections -Wall -Wextra
    )
    target_link_options(stm32f4_smartcar.elf PRIVATE
        ${MCU_FLAGS}
        -T "${CMAKE_CURRENT_SOURCE_DIR}/target_stm32f4/STM32F407VGTx_FLASH.ld"
        -Wl,--gc-sections
        --specs=nano.specs
        --specs=nosys.specs
        -lm
    )
    add_custom_command(TARGET stm32f4_smartcar.elf POST_BUILD
        COMMAND ${CMAKE_SIZE} $<TARGET_FILE:stm32f4_smartcar.elf>
    )
endif()
