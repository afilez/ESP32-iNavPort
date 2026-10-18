cmake_minimum_required(VERSION 3.16)

add_compile_options(-Wall -Werror=all -Wno-error=unused-function)

# Use CMAKE_SOURCE_DIR to locate platform-specific sources at project root level
if(CONFIG_TARGET_ESP32C6)
    file(GLOB_RECURSE PLATFORM_SOURCES "${CMAKE_SOURCE_DIR}/esp32c6/*.c")
    set(PLATFORM_INCLUDE_DIRS "${CMAKE_SOURCE_DIR}/esp32c6")
elseif(CONFIG_TARGET_STM32F401)
    file(GLOB_RECURSE PLATFORM_SOURCES "${CMAKE_SOURCE_DIR}/stm32f401/*.c")
    set(PLATFORM_INCLUDE_DIRS "${CMAKE_SOURCE_DIR}/stm32f401")
else()
    file(GLOB_RECURSE PLATFORM_SOURCES "${CMAKE_SOURCE_DIR}/esp32c6/*.c")
    set(PLATFORM_INCLUDE_DIRS "${CMAKE_SOURCE_DIR}/esp32c6")
endif()

idf_component_register(
    SRCS "main.c" ${PLATFORM_SOURCES}
    INCLUDE_DIRS "main/" "hw/" "${PLATFORM_INCLUDE_DIRS}"
    REQUIRES driver esp_hal json math
)
