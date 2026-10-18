cmake_minimum_required(VERSION 3.16)

add_compile_options(-Wall -Werror=all -Wno-error=unused-function)

file(GLOB_RECURSE PLATFORM_SOURCES "esp32c6/*.c")

idf_component_register(
    SRCS "main.c" ${PLATFORM_SOURCES}
    INCLUDE_DIRS "main/" "hw/" "esp32c6/"
    REQUIRES driver esp_hal json math
)
