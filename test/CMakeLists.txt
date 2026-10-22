cmake_minimum_required(VERSION 3.10)
project(sensor_converter_tests LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

include_directories(
    ${CMAKE_SOURCE_DIR}/../main
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp
    ${CMAKE_SOURCE_DIR}/../main/protocol/crsf
    ${CMAKE_SOURCE_DIR}/../main/protocol/ibus
    ${CMAKE_SOURCE_DIR}/../main/rc
    ${CMAKE_SOURCE_DIR}/../main/bridge
    ${CMAKE_SOURCE_DIR}/../hw
    ${CMAKE_SOURCE_DIR}/vendor/unity/src
    ${CMAKE_SOURCE_DIR}/spec/mocks
)

file(GLOB TEST_SOURCES "spec/test_*.c")
add_executable(sensor_converter_tests
    spec/test_runner.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_protocol.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_sensor.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/crsf/crsf_protocol.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/ibus/ibus_protocol.c
    ${CMAKE_SOURCE_DIR}/../main/bridge/msp_to_crsf.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)

target_link_libraries(sensor_converter_tests -lm)

add_executable(ibus_master_tests
    spec/test_ibus_master.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/ibus/ibus_master.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(ibus_master_tests PRIVATE TEST_MODE)
target_link_libraries(ibus_master_tests -lm)

add_executable(rc_output_tests
    spec/test_rc_output.c
    ${CMAKE_SOURCE_DIR}/../main/rc/rc_output.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(rc_output_tests PRIVATE CONFIG_TARGET_ESP32C6_LP_MSP_CRSF_IBUS_PWM=1)
target_link_libraries(rc_output_tests -lm)

add_executable(ibus_slave_tests
    spec/test_ibus_slave.c
    spec/mocks/fake_uart.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/ibus/ibus_slave.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(ibus_slave_tests PRIVATE TEST_MODE)
target_link_libraries(ibus_slave_tests -lm)

add_executable(ibus_esc_tests
    spec/test_ibus_esc.c
    spec/mocks/fake_uart.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/ibus/ibus_esc.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(ibus_esc_tests PRIVATE TEST_MODE)
target_link_libraries(ibus_esc_tests -lm)

add_executable(rc_source_ibus_tests
    spec/test_rc_source_ibus.c
    ${CMAKE_SOURCE_DIR}/../main/rc/rc_source.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(rc_source_ibus_tests PRIVATE CONFIG_TARGET_ESP32C6_LP_MSP_IBUS2_PWM=1)
target_link_libraries(rc_source_ibus_tests -lm)

add_executable(ibus_dual_endpoint_tests
    spec/test_ibus_dual_endpoint.c
    spec/mocks/fake_uart.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/ibus/ibus_slave.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/ibus/ibus_esc.c
    ${CMAKE_SOURCE_DIR}/../main/bridge/ibus_telemetry.c
    ${CMAKE_SOURCE_DIR}/../main/rc/rc_source.c
    ${CMAKE_SOURCE_DIR}/../main/rc/rc_output.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(ibus_dual_endpoint_tests PRIVATE CONFIG_TARGET_ESP32C6_LP_MSP_IBUS2_PWM=1)
target_link_libraries(ibus_dual_endpoint_tests -lm)
