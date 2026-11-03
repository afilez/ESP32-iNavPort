cmake_minimum_required(VERSION 3.16)

# STM32F401 standalone bare-metal build (requires arm-none-eabi-gcc)
set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_SOURCE_DIR}/toolchain.cmake")
project(sensor_converter_stm32 C ASM)

add_compile_definitions(TARGET_STM32F401 TARGET_BRG_F401_MSP_CRSF)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

# Remove ASM compile definitions — ARM assembler doesn't understand --defspec
set(CMAKE_ASM_COMPILE_OBJECT "<CMAKE_ASM_COMPILER> <INCLUDES> <FLAGS> -o <OBJECT> -c <SOURCE>")

# Project root (parent of stm32f401/)
set(PROJECT_ROOT "${CMAKE_SOURCE_DIR}/..")

# Startup and system files
set(STM32_STARTUP_SRCS
    "${CMAKE_CURRENT_SOURCE_DIR}/startup_stm32f401xc.s"
    "${CMAKE_CURRENT_SOURCE_DIR}/system_stm32f4xx.c"
)

# Shared application sources
set(SHARED_APPL_SRCS
    "${PROJECT_ROOT}/main/main.c"
    "${PROJECT_ROOT}/main/uart/uart_manager.c"
    "${PROJECT_ROOT}/main/uart/serial_port.c"
    "${PROJECT_ROOT}/main/config/port_config.c"
    "${PROJECT_ROOT}/main/config/param.c"
    "${PROJECT_ROOT}/main/config/param_defaults.c"
    "${PROJECT_ROOT}/main/bridge/msp_to_crsf.c"
    "${PROJECT_ROOT}/main/protocol/msp/msp_protocol.c"
    "${PROJECT_ROOT}/main/protocol/msp/msp_sensor.c"
    "${PROJECT_ROOT}/main/protocol/crsf/crsf_protocol.c"
    "${PROJECT_ROOT}/main/protocol/ibus/ibus_protocol.c"
    "${PROJECT_ROOT}/main/math/fixed.c"
    "${PROJECT_ROOT}/main/fc_log.c"
    "${PROJECT_ROOT}/third_party/libfixmath/fix16.c"
    "${PROJECT_ROOT}/third_party/libfixmath/fix16_sqrt.c"
)

set_source_files_properties(
    "${PROJECT_ROOT}/third_party/libfixmath/fix16.c"
    "${PROJECT_ROOT}/third_party/libfixmath/fix16_sqrt.c"
    PROPERTIES COMPILE_DEFINITIONS "FIXMATH_NO_CACHE"
)

# STM32F401 platform-specific sources
set(STM32_PLATFORM_SRCS
    "${PROJECT_ROOT}/stm32f401/hal_uart.c"
    "${PROJECT_ROOT}/stm32f401/fc_log_port.c"
    "${PROJECT_ROOT}/stm32f401/platform.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/syscalls.c"
)

set(ALL_SRCS
    ${STM32_STARTUP_SRCS}
    ${SHARED_APPL_SRCS}
    ${STM32_PLATFORM_SRCS}
)

include_directories(
    "${PROJECT_ROOT}/main"
    "${PROJECT_ROOT}/main/math"
    "${PROJECT_ROOT}/third_party/libfixmath"
    "${PROJECT_ROOT}/hw"
    "${PROJECT_ROOT}/stm32f401"
)

add_executable(sensor_converter.elf ${ALL_SRCS})

# Explicit linker settings for executable
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -specs=nosys.specs -Wl,--gc-sections -Wl,-Map=sensor_converter.map")
target_link_libraries(sensor_converter.elf PRIVATE m)

# Override object linking dependencies to include linker script
set_source_files_properties(${ALL_SRCS} PROPERTIES OBJECT_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/linker.ld")

# Build output formats (HEX, BIN, size report)
add_custom_command(TARGET sensor_converter.elf POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:sensor_converter.elf> sensor_converter.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:sensor_converter.elf> sensor_converter.bin
    COMMAND arm-none-eabi-size --format=berkeley $<TARGET_FILE:sensor_converter.elf>
    COMMENT "Generating HEX, BIN, and size report"
    WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}
)

message(STATUS "STM32F401 bare-metal build configured:")
message(STATUS "  MCU: STM32F401 (Cortex-M4, hard float)")
message(STATUS "  Startup: ${STM32_STARTUP_SRCS}")
