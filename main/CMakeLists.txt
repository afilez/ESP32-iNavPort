cmake_minimum_required(VERSION 3.16)

# Use CMAKE_SOURCE_DIR to locate platform-specific sources at project root level
if(CONFIG_TARGET_ESP32C6 OR CONFIG_TARGET_ESP32C6_LP_MSP_0_IBUS OR CONFIG_TARGET_ESP32C6_LP_MSP_CRSF2_PWM OR CONFIG_TARGET_ESP32C6_LP_MSP_CRSF_IBUS_PWM OR CONFIG_TARGET_ESP32C6_LP_MSP_IBUS2_PWM)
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

if((CONFIG_TARGET_ESP32C6_LP_MSP_0_IBUS OR CONFIG_TARGET_ESP32C6_LP_MSP_CRSF2_PWM OR CONFIG_TARGET_ESP32C6_LP_MSP_CRSF_IBUS_PWM OR CONFIG_TARGET_ESP32C6_LP_MSP_IBUS2_PWM) AND NOT (CONFIG_ULP_COPROC_ENABLED AND CONFIG_ULP_COPROC_TYPE_LP_CORE))
    message(FATAL_ERROR "LP MSP targets require CONFIG_ULP_COPROC_ENABLED and CONFIG_ULP_COPROC_TYPE_LP_CORE")
endif()

# The generic ESP32C6 target binds no LP UART (TARGET_LP_UART 0), so it must
# not compile the LP MSP driver even when ULP is enabled globally.
if(NOT (CONFIG_ULP_COPROC_ENABLED AND CONFIG_ULP_COPROC_TYPE_LP_CORE)
   OR CONFIG_TARGET_ESP32C6)
    list(FILTER PLATFORM_SOURCES EXCLUDE REGEX "/lp_uart_msp\\.c$")
endif()

idf_component_register(
    SRCS
        "main.c"
        "uart/uart_manager.c"
        "bridge/msp_to_crsf.c"
        "bridge/crsf_bridge.c"
        "protocol/msp/msp_protocol.c"
        "protocol/msp/msp_sensor.c"
        "protocol/crsf/crsf_protocol.c"
        "protocol/ibus/ibus_protocol.c"
        "protocol/ibus/ibus_master.c"
        "protocol/ibus/ibus_slave.c"
        "protocol/ibus/ibus_esc.c"
        "bridge/ibus_telemetry.c"
        "pwm/pwm_output.c"
        "rc/rc_source.c"
        "rc/rc_output.c"
        ${PLATFORM_SOURCES}
    INCLUDE_DIRS "." "../hw" "${PLATFORM_INCLUDE_DIRS}"
    REQUIRES driver ulp esp_driver_ledc esp_driver_mcpwm esp_timer
)

if(CONFIG_ULP_COPROC_ENABLED AND CONFIG_ULP_COPROC_TYPE_LP_CORE)
    set(ulp_app_name lp_msp)
    set(ulp_lp_core_sources "../esp32c6/lp_core/msp_rx.c")
    set(ulp_exp_dep_srcs "../esp32c6/lp_uart_msp.c")
    ulp_embed_binary(${ulp_app_name} "${ulp_lp_core_sources}" "${ulp_exp_dep_srcs}")
endif()

target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Werror=all -Wno-error=unused-function -Wno-error=unused-const-variable)
