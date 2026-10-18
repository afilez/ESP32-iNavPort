cmake_minimum_required(VERSION 3.16)

# STM32F401 bare-metal build (no ESP-IDF/STM32CubeIDE required)
# This builds a standalone executable for STM32F401.
# Requires: arm-none-eabi-gcc, arm-none-eabi-binutils, CMSIS & STM32F4 HAL available.
# Usage: mkdir -p stm32f401/build && cd stm32f401/build && cmake -DTARGET_DIR=/path/to/STM32Cube_F4 ..

project(sensor_converter_stm32 C)

Set(CMAKE_C_STANDARD 11)
Set(CMAKE_C_STANDARD_REQUIRED ON)

# MCU flags (ARM Cortex-M4, hard float)
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16 -ffunction-sections -fdata-sections")

# Project root (parent of stm32f401/)
set(PROJECT_ROOT "${CMAKE_SOURCE_DIR}/..")

# Shared application sources (all non-platform-specific code)
set(SHARED_SRCS
    "${PROJECT_ROOT}/main/main.c"
    "${PROJECT_ROOT}/main/uart/uart_manager.c"
    "${PROJECT_ROOT}/main/bridge/msp_to_crsf.c"
    "${PROJECT_ROOT}/main/protocol/msp/msp_protocol.c"
    "${PROJECT_ROOT}/main/protocol/msp/msp_sensor.c"
    "${PROJECT_ROOT}/main/protocol/crsf/crsf_protocol.c"
    "${PROJECT_ROOT}/main/protocol/ibus/ibus_protocol.c"
)

# STM32 platform-specific sources
set(PLATFORM_SRCS
    "${PROJECT_ROOT}/stm32f401/hal_uart.c"
    "${PROJECT_ROOT}/stm32f401/platform.c"
)

# Include directories
include_directories(
    "${PROJECT_ROOT}/main"
    "${PROJECT_ROOT}/hw"
    "${PROJECT_ROOT}/stm32f401"
)

# External dependencies (STM32 CMSIS + HAL) - configure TARGET_DIR for your setup
if(TARGET_DIR)
    include_directories(
        "${TARGET_DIR}/CMSIS/Include"
        "${TARGET_DIR}/CMSIS/Device/ST/STM32F4xx/Include"
        "${TARGET_DIR}/Drivers/STM32F4xx_HAL_Driver/Inc"
        "${TARGET_DIR}/Drivers/STM32F4xx_HAL_Driver/Inc/Legacy"
    )
endif()

# Add executable target
add_executable(sensor_converter.elf
    ${SHARED_SRCS} ${PLATFORM_SRCS}
)

# Optional custom linker script
if(LINKER_SCRIPT)
    set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -T${LINKER_SCRIPT}")
else()
    set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -T${CMAKE_SOURCE_DIR}/linker.ld")
endif()

set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -Wl,-Map=sensor_converter.map -Wl,--gc-sections -specs=nano.specs")

# Link against math library and optional CMSIS math
if(TARGET_DIR)
    set(STM32_LIBRARIES)
    if(EXISTS "${TARGET_DIR}/Lib/STM32F4xx_HAL_Driver.a")
        list(APPEND STM32_LIBRARIES "${TARGET_DIR}/Lib/STM32F4xx_HAL_Driver.a")
    endif()
    set_property(TARGET sensor_converter.elf APPEND PROPERTY LINK_LIBRARIES ${STM32_LIBRARIES})
endif()

# Output hex and bin
add_custom_command(TARGET sensor_converter.elf POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:sensor_converter.elf> sensor_converter.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:sensor_converter.elf> sensor_converter.bin
    COMMENT "Generating HEX and BIN"
)

message(STATUS "STM32F401 build configured:")
message(STATUS "  Shared sources: ${SHARED_SRCS}")
message(STATUS "  Platform sources: ${PLATFORM_SRCS}")
message(STATUS "  MCu: STM32F401 (Cortex-M4, hard float)")
