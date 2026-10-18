cmake_minimum_required(VERSION 3.16)

# STM32F401 standalone build (requires: arm-none-eabi-gcc, CMSIS, STM32F4 HAL)
# Usage: mkdir -p stm32f401/build && cd stm32f401/build && \
#   cmake -DCMAKE_C_COMPILER=arm-none-eabi-gcc -DTARGET_DIR=/path/to/STM32Cube_F4 ..
project(sensor_converter_stm32 C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

# MCU flags (ARM Cortex-M4, hard float)
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16 -ffunction-sections -fdata-sections")
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16 -specs=nano.specs -Wl,--gc-sections")

# Project root (parent of stm32f401/)
set(PROJECT_ROOT "${CMAKE_SOURCE_DIR}/..")

# Startup and system files
set(STM32_STARTUP_SRCS
    "${CMAKE_CURRENT_SOURCE_DIR}/startup_stm32f401xc.s"
    "${CMAKE_CURRENT_SOURCE_DIR}/system_stm32f4xx.c"
)

# Shared application sources (all non-platform-specific)
set(SHARED_APPL_SRCS
    "${PROJECT_ROOT}/main/main.c"
    "${PROJECT_ROOT}/main/uart/uart_manager.c"
    "${PROJECT_ROOT}/main/bridge/msp_to_crsf.c"
    "${PROJECT_ROOT}/main/protocol/msp/msp_protocol.c"
    "${PROJECT_ROOT}/main/protocol/msp/msp_sensor.c"
    "${PROJECT_ROOT}/main/protocol/crsf/crsf_protocol.c"
    "${PROJECT_ROOT}/main/protocol/ibus/ibus_protocol.c"
)

# STM32F401 platform-specific sources
set(STM32_PLATFORM_SRCS
    "${PROJECT_ROOT}/stm32f401/hal_uart.c"
    "${PROJECT_ROOT}/stm32f401/platform.c"
)

# All source files combined
set(ALL_SRCS
    ${STM32_STARTUP_SRCS}
    ${SHARED_APPL_SRCS}
    ${STM32_PLATFORM_SRCS}
)

# Include directories
include_directories(
    "${PROJECT_ROOT}/main"
    "${PROJECT_ROOT}/hw"
    "${PROJECT_ROOT}/stm32f401"
)

if(TARGET_DIR)
    include_directories(
        "${TARGET_DIR}/CMSIS/Include"
        "${TARGET_DIR}/CMSIS/Device/ST/STM32F4xx/Include"
        "${TARGET_DIR}/Drivers/STM32F4xx_HAL_Driver/Inc"
        "${TARGET_DIR}/Drivers/STM32F4xx_HAL_Driver/Inc/Legacy"
    )
    
    # Add HAL source files directly (no need for separate library)
    file(GLOB_RECURSE HAL_SRCS "${TARGET_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/*.c")
    
    list(APPEND ALL_SRCS ${HAL_SRCS})
endif()

# Add executable target
add_executable(sensor_converter.elf ${ALL_SRCS})

# Linker script
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -T${CMAKE_CURRENT_SOURCE_DIR}/linker.ld -Wl,-Map=sensor_converter.map")

# Build output formats
add_custom_command(TARGET sensor_converter.elf POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:sensor_converter.elf> sensor_converter.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:sensor_converter.elf> sensor_converter.bin
    COMMAND ${CMAKE_SIZE} sensor_converter.elf
    COMMENT "Generating HEX, BIN, and size report"
)

message(STATUS "STM32F401 build configured:")
message(STATUS "  Startup files: ${STM32_STARTUP_SRCS}")
message(STATUS "  Platform sources: ${STM32_PLATFORM_SRCS}")
message(STATUS "  MCU: STM32F401 (Cortex-M4, hard float)")

if(TARGET_DIR)
    message(STATUS "  HAL sources: ${HAL_SRCS} (${HAL_SRCS_COUNT} files)")
else()
    message(STATUS "  WARNING: Set TARGET_DIR for STM32Cube HAL")
endif()
