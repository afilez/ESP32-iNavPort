cmake_minimum_required(VERSION 3.10)
project(sensor_converter_tests LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

include_directories(
    ${CMAKE_SOURCE_DIR}/../main
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp
    ${CMAKE_SOURCE_DIR}/../main/protocol/crsf
    ${CMAKE_SOURCE_DIR}/../main/protocol/ibus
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

set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -DTEST_MODE")
target_link_libraries(sensor_converter_tests -lm)
