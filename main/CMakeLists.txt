cmake_minimum_required(VERSION 3.16)

# Use CMAKE_SOURCE_DIR to locate platform-specific sources at project root level
if(CONFIG_TARGET_ESP32C6 OR CONFIG_TARGET_ESP32C6_LP_MSP_0_IBUS)
    file(GLOB_RECURSE PLATFORM_SOURCES "${CMAKE_SOURCE_DIR}/esp32c6/*.c")
    list(FILTER PLATFORM_SOURCES EXCLUDE REGEX "/lp_core/")
    set(PLATFORM_INCLUDE_DIRS "${CMAKE_SOURCE_DIR}/esp32c6")
elseif(CONFIG_TARGET_STM32F401)
    file(GLOB_RECURSE PLATFORM_SOURCES "${CMAKE_SOURCE_DIR}/stm32f401/*.c")
    set(PLATFORM_INCLUDE_DIRS "${CMAKE_SOURCE_DIR}/stm32f401")
else()
    file(GLOB_RECURSE PLATFORM_SOURCES "${CMAKE_SOURCE_DIR}/esp32c6/*.c")
    list(FILTER PLATFORM_SOURCES EXCLUDE REGEX "/lp_core/")
    set(PLATFORM_INCLUDE_DIRS "${CMAKE_SOURCE_DIR}/esp32c6")
endif()

if(CONFIG_TARGET_ESP32C6_LP_MSP_0_IBUS AND NOT (CONFIG_ULP_COPROC_ENABLED AND CONFIG_ULP_COPROC_TYPE_LP_CORE))
    message(FATAL_ERROR "TARGET_ESP32C6_LP_MSP_0_IBUS requires CONFIG_ULP_COPROC_ENABLED and CONFIG_ULP_COPROC_TYPE_LP_CORE")
endif()

if(NOT (CONFIG_ULP_COPROC_ENABLED AND CONFIG_ULP_COPROC_TYPE_LP_CORE))
    list(FILTER PLATFORM_SOURCES EXCLUDE REGEX "/lp_uart_msp\\.c$")
endif()

idf_component_register(
    SRCS
        "main.c"
        "uart/uart_manager.c"
        "bridge/msp_to_crsf.c"
        "protocol/msp/msp_protocol.c"
        "protocol/msp/msp_sensor.c"
        "protocol/crsf/crsf_protocol.c"
        "protocol/ibus/ibus_protocol.c"
        ${PLATFORM_SOURCES}
    INCLUDE_DIRS "." "../hw" "${PLATFORM_INCLUDE_DIRS}"
    REQUIRES driver ulp
)

if(CONFIG_ULP_COPROC_ENABLED AND CONFIG_ULP_COPROC_TYPE_LP_CORE)
    set(ulp_app_name lp_msp)
    set(ulp_lp_core_sources "../esp32c6/lp_core/msp_rx.c")
    set(ulp_exp_dep_srcs "../esp32c6/lp_uart_msp.c")
    ulp_embed_binary(${ulp_app_name} "${ulp_lp_core_sources}" "${ulp_exp_dep_srcs}")
endif()

target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Werror=all -Wno-error=unused-function -Wno-error=unused-const-variable)
