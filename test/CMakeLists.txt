cmake_minimum_required(VERSION 3.10)
project(sensor_converter_tests LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

enable_testing()

add_compile_definitions(USE_AUTOTUNE_FIXED_WING=1 OUTPUT_MODEL_TEST_HOOKS=1)

find_package(Python3 COMPONENTS Interpreter REQUIRED)

include_directories(
    ${CMAKE_SOURCE_DIR}/../main
    ${CMAKE_SOURCE_DIR}/../main/cli
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp
    ${CMAKE_SOURCE_DIR}/../main/protocol/crsf
    ${CMAKE_SOURCE_DIR}/../main/protocol/ibus
    ${CMAKE_SOURCE_DIR}/../main/protocol/sbus
    ${CMAKE_SOURCE_DIR}/../main/rc
    ${CMAKE_SOURCE_DIR}/../main/bridge
    ${CMAKE_SOURCE_DIR}/../main/led
    ${CMAKE_SOURCE_DIR}/../hw
    ${CMAKE_SOURCE_DIR}/vendor/unity/src
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath
    ${CMAKE_SOURCE_DIR}/spec/mocks
)

set(SENSOR_DRIVER_SOURCES
    ${CMAKE_SOURCE_DIR}/../main/fc/hil.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/mpu6050.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/bmp180.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/mag.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/driver_registry.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/accgyro_mpu_common.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/accgyro_mpu6050.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/accgyro_mpu6500.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/accgyro_mpu9250.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/accgyro_icm20602.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/compass_qmc5883l.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/compass_qmc5883p.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/compass_hmc5883l.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/compass_ak8963.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/baro_bmp180.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/baro_bmp280.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/barometer.c
)

add_executable(sensor_converter_tests
    spec/test_runner.c
    ${CMAKE_SOURCE_DIR}/../main/fc/hil.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_protocol.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_sensor.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/crsf/crsf_protocol.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/crsf/crsf_protocol_compat.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/ibus/ibus_protocol.c
    ${CMAKE_SOURCE_DIR}/../main/bridge/msp_to_crsf.c
    ${CMAKE_SOURCE_DIR}/../main/bridge/msp_to_crsf_compat.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)

target_link_libraries(sensor_converter_tests fixmath_host -lm)
target_compile_definitions(sensor_converter_tests PRIVATE CONFIG_TARGET_FC_C6_GY87=1)
add_test(NAME sensor_converter_tests COMMAND sensor_converter_tests)

add_executable(msp_protocol_v2_tests
    spec/test_msp_protocol_v2.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_protocol.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_link_libraries(msp_protocol_v2_tests -lm)
add_test(NAME msp_protocol_v2_tests COMMAND msp_protocol_v2_tests)

add_executable(msp_sensor_tests
    spec/test_msp_sensor.c
    ${CMAKE_SOURCE_DIR}/../main/fc/hil.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_protocol.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_sensor.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_link_libraries(msp_sensor_tests fixmath_host -lm)
target_compile_definitions(msp_sensor_tests PRIVATE CONFIG_TARGET_FC_C6_GY87=1)
add_test(NAME msp_sensor_tests COMMAND msp_sensor_tests)

add_executable(msp_serial_tests
    spec/test_msp_serial.c
    spec/mocks/mock_msp_serial_platform.c
    ${CMAKE_SOURCE_DIR}/../main/fc/hil.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_protocol.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_sensor.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_serial.c
    ${CMAKE_SOURCE_DIR}/../main/bridge/msp_to_crsf.c
    ${CMAKE_SOURCE_DIR}/../main/bridge/msp_to_crsf_compat.c
    ${CMAKE_SOURCE_DIR}/../main/uart/serial_port.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_link_libraries(msp_serial_tests fixmath_host -lm)
target_compile_definitions(msp_serial_tests PRIVATE CONFIG_TARGET_FC_C6_GY87=1)
add_test(NAME msp_serial_tests COMMAND msp_serial_tests)

add_executable(test_msp_serial_ble
    spec/test_msp_serial_ble.c
    spec/mocks/mock_msp_serial_platform.c
    ${CMAKE_SOURCE_DIR}/../main/fc/hil.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_protocol.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_sensor.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_serial.c
    ${CMAKE_SOURCE_DIR}/../main/bridge/msp_to_crsf.c
    ${CMAKE_SOURCE_DIR}/../main/bridge/msp_to_crsf_compat.c
    ${CMAKE_SOURCE_DIR}/../main/uart/serial_port.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_link_libraries(test_msp_serial_ble fixmath_host -lm)
target_compile_definitions(test_msp_serial_ble PRIVATE
    CONFIG_TARGET_FC_C6_GY87=1 CONFIG_BT_ENABLED=1)
add_test(NAME test_msp_serial_ble COMMAND test_msp_serial_ble)

add_executable(sbus_parser_tests
    spec/test_sbus.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/sbus/sbus.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_options(sbus_parser_tests PRIVATE -Wall -Wextra -Werror)
add_test(NAME sbus_parser_tests COMMAND sbus_parser_tests)

add_executable(test_sbus_output
    spec/test_sbus_output.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/sbus/sbus_output.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/sbus/sbus.c
    ${CMAKE_SOURCE_DIR}/../main/uart/serial_port.c
    ${CMAKE_SOURCE_DIR}/spec/mocks/mock_serial_platform.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_options(test_sbus_output PRIVATE -Wall -Wextra -Werror)
target_compile_definitions(test_sbus_output PRIVATE CONFIG_TARGET_FC_C6_GY87=1)
add_test(NAME test_sbus_output COMMAND test_sbus_output)

set(RX_SOURCES
    ${CMAKE_SOURCE_DIR}/../main/fc/hil.c
    ${CMAKE_SOURCE_DIR}/../main/rx/rx.c
    ${CMAKE_SOURCE_DIR}/../main/rc/failsafe.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/rx/rx_crsf.c
    ${CMAKE_SOURCE_DIR}/../main/rx/rx_ibus.c
    ${CMAKE_SOURCE_DIR}/../main/rx/rx_sbus.c
    ${CMAKE_SOURCE_DIR}/../main/rx/rx_jetiexbus.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/crsf/crsf_protocol.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/ibus/ibus_slave.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/jeti/jeti_exbus_protocol.c
    ${CMAKE_SOURCE_DIR}/../main/uart/serial_port.c
    ${CMAKE_SOURCE_DIR}/spec/mocks/mock_serial_platform.c
)

add_executable(test_rx
    spec/test_rx.c
    spec/mocks/fake_uart.c
    spec/fc_log_stub.c
    ${CMAKE_SOURCE_DIR}/../main/fc_log.c
    ${RX_SOURCES}
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_rx PRIVATE TEST_MODE CONFIG_TARGET_FC_C6_GY87=1)
target_link_libraries(test_rx -lm)
add_test(NAME test_rx COMMAND test_rx)

add_executable(test_rx_ibus
    spec/test_rx_ibus.c
    spec/mocks/fake_uart.c
    spec/fc_log_stub.c
    ${CMAKE_SOURCE_DIR}/../main/fc_log.c
    ${RX_SOURCES}
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_rx_ibus PRIVATE TEST_MODE CONFIG_TARGET_FC_C6_GY87=1)
target_link_libraries(test_rx_ibus -lm)
add_test(NAME test_rx_ibus COMMAND test_rx_ibus)

add_executable(test_rx_sbus
    spec/test_rx_sbus.c
    spec/mocks/fake_uart.c
    spec/fc_log_stub.c
    ${CMAKE_SOURCE_DIR}/../main/fc_log.c
    ${RX_SOURCES}
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_rx_sbus PRIVATE TEST_MODE CONFIG_TARGET_FC_C6_GY87=1)
target_link_libraries(test_rx_sbus -lm)
add_test(NAME test_rx_sbus COMMAND test_rx_sbus)

add_executable(test_rx_jeti
    spec/test_rx_jeti.c
    spec/mocks/fake_uart.c
    spec/fc_log_stub.c
    ${CMAKE_SOURCE_DIR}/../main/fc_log.c
    ${RX_SOURCES}
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_rx_jeti PRIVATE TEST_MODE CONFIG_TARGET_FC_C6_GY87=1)
target_link_libraries(test_rx_jeti -lm)
add_test(NAME test_rx_jeti COMMAND test_rx_jeti)

add_executable(test_jeti_telem
    spec/test_jeti_telem.c
    spec/mocks/mock_serial_platform.c
    ${CMAKE_SOURCE_DIR}/../main/telemetry/jeti_telem.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/jeti/jeti_exbus_protocol.c
    ${CMAKE_SOURCE_DIR}/../main/rx/rx_jetiexbus.c
    ${CMAKE_SOURCE_DIR}/../main/uart/serial_port.c
    ${CMAKE_SOURCE_DIR}/../main/config/feature_map.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_jeti_telem PRIVATE TEST_MODE CONFIG_TARGET_FC_C6_GY87=1)
target_compile_options(test_jeti_telem PRIVATE -Wall -Wextra -Werror)
target_link_libraries(test_jeti_telem -lm)
add_test(NAME test_jeti_telem COMMAND test_jeti_telem)

include_directories(
    ${CMAKE_SOURCE_DIR}/../main/math
    ${CMAKE_SOURCE_DIR}/../main/attitude
    ${CMAKE_SOURCE_DIR}/../main/control
    ${CMAKE_SOURCE_DIR}/../main/config
    ${CMAKE_SOURCE_DIR}/../main/sensors
    ${CMAKE_SOURCE_DIR}/../main/nav
    ${CMAKE_SOURCE_DIR}/spec
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath
)

add_library(fixmath_host STATIC
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath/fix16.c
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath/fix16_sqrt.c
)
target_compile_definitions(fixmath_host PRIVATE FIXMATH_NO_CACHE)
target_include_directories(fixmath_host PUBLIC ${CMAKE_SOURCE_DIR}/../third_party/libfixmath)

add_executable(test_units
    spec/test_units.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_link_libraries(test_units m)
add_test(NAME test_units COMMAND test_units)

add_executable(test_scheduler
    spec/test_scheduler.c
    ${CMAKE_SOURCE_DIR}/../main/sched/scheduler.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_scheduler PRIVATE TEST_MODE CONFIG_TARGET_FC_C6_GY87=1)
target_link_libraries(test_scheduler m)
add_test(NAME test_scheduler COMMAND test_scheduler)

add_executable(test_fake_clock
    spec/test_fake_clock.c
    spec/mocks/fake_clock.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_fake_clock PRIVATE TEST_MODE CONFIG_TARGET_FC_C6_GY87=1)
add_test(NAME test_fake_clock COMMAND test_fake_clock)

add_executable(test_fixed_primitives
    spec/test_fixed_primitives.c
    ${CMAKE_SOURCE_DIR}/spec/mocks/float_ref.c
    ${CMAKE_SOURCE_DIR}/../main/math
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_link_libraries(test_fixed_primitives fixmath_host m)
add_test(NAME test_fixed_primitives COMMAND test_fixed_primitives)

add_executable(test_fixed_transcendental
    spec/test_fixed_transcendental.c
    ${CMAKE_SOURCE_DIR}/spec/mocks/float_ref.c
    ${CMAKE_SOURCE_DIR}/../main/math
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_link_libraries(test_fixed_transcendental fixmath_host m)
add_test(NAME test_fixed_transcendental COMMAND test_fixed_transcendental)

add_executable(test_fixed_composition
    spec/test_fixed_composition.c
    ${CMAKE_SOURCE_DIR}/spec/mocks/float_ref.c
    ${CMAKE_SOURCE_DIR}/../main/math
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_link_libraries(test_fixed_composition fixmath_host m)
add_test(NAME test_fixed_composition COMMAND test_fixed_composition)

add_executable(test_attitude_math
    spec/test_attitude_math.c
    ${CMAKE_SOURCE_DIR}/../main/math/attitude_math.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_link_libraries(test_attitude_math fixmath_host m)
add_test(NAME test_attitude_math COMMAND test_attitude_math)

add_executable(test_fft_q15
    spec/test_fft_q15.c
    ${CMAKE_SOURCE_DIR}/../main/math/fft_q15.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_link_libraries(test_fft_q15 fixmath_host m)
target_compile_options(test_fft_q15 PRIVATE -Wall -Wextra -Werror)
add_test(NAME test_fft_q15 COMMAND test_fft_q15)

add_executable(test_gyro_analysis
    spec/test_gyro_analysis.c
    ${CMAKE_SOURCE_DIR}/../main/attitude/gyro_analysis.c
    ${CMAKE_SOURCE_DIR}/../main/math/fft_q15.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_link_libraries(test_gyro_analysis fixmath_host m)
target_compile_options(test_gyro_analysis PRIVATE -Wall -Wextra -Werror)
add_test(NAME test_gyro_analysis COMMAND test_gyro_analysis)

add_executable(test_fc_log
    spec/test_fc_log.c
    spec/fc_log_stub.c
    ${CMAKE_SOURCE_DIR}/../main/fc_log.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
add_test(NAME test_fc_log COMMAND test_fc_log)

add_executable(test_param_defaults
    spec/test_param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_param_defaults PRIVATE CONFIG_TARGET_FC_C6_GY87=1)
add_test(NAME test_param_defaults COMMAND test_param_defaults)

add_executable(test_mpu6050
    spec/test_mpu6050.c
    spec/mocks/mock_i2c.c
    spec/mocks/fake_clock.c
    ${SENSOR_DRIVER_SOURCES}
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_mpu6050 PRIVATE TEST_MODE CONFIG_TARGET_FC_C6_GY87=1)
target_link_libraries(test_mpu6050 fixmath_host m)
add_test(NAME test_mpu6050 COMMAND test_mpu6050)

add_executable(test_bmp180
    spec/test_bmp180.c
    spec/mocks/mock_i2c.c
    ${SENSOR_DRIVER_SOURCES}
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_bmp180 PRIVATE TEST_MODE CONFIG_TARGET_FC_C6_GY87=1)
target_link_libraries(test_bmp180 fixmath_host m)
add_test(NAME test_bmp180 COMMAND test_bmp180)

add_executable(test_mag
    spec/test_mag.c
    spec/mocks/mock_i2c.c
    ${SENSOR_DRIVER_SOURCES}
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_mag PRIVATE TEST_MODE CONFIG_TARGET_FC_C6_GY87=1)
target_link_libraries(test_mag fixmath_host m)
add_test(NAME test_mag COMMAND test_mag)

add_executable(test_mag_cal
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath/fix16.c
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath/fix16_sqrt.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    spec/test_mag_cal.c
    spec/mocks/fake_rx.c
    spec/mocks/fake_storage.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/mag_cal.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/config/storage.c
    ${CMAKE_SOURCE_DIR}/../main/nav/mission.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg.c
    ${CMAKE_SOURCE_DIR}/../main/osd/osd_layouts.c
    ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/../main/led/led_config.c
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_conditions.c
    ${CMAKE_SOURCE_DIR}/../main/fc/legacy_config.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_model.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_candidate.c
    ${CMAKE_SOURCE_DIR}/../main/control/mixer.c
    ${CMAKE_SOURCE_DIR}/../main/config/feature_map.c
    ${CMAKE_SOURCE_DIR}/../main/fc/input_table.c
    ${CMAKE_SOURCE_DIR}/../main/fc/controlrate_profile.c
    ${CMAKE_SOURCE_DIR}/spec/mocks/stub_control_limits.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

target_link_libraries(test_mag_cal fixmath_host m)
target_compile_definitions(test_mag_cal PRIVATE CONFIG_TARGET_FC_C6_GY87=1)
add_test(NAME test_mag_cal COMMAND test_mag_cal)

add_executable(test_calibration
    spec/test_calibration.c
    spec/mocks/fake_rx.c
    spec/mocks/fake_storage.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/calibration.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/mag_cal.c
    ${CMAKE_SOURCE_DIR}/../main/config/feature_map.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/config/storage.c
    ${CMAKE_SOURCE_DIR}/../main/nav/mission.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg.c
    ${CMAKE_SOURCE_DIR}/../main/osd/osd_layouts.c
    ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
    ${CMAKE_SOURCE_DIR}/../main/led/led_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg_registry.c
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_conditions.c
    ${CMAKE_SOURCE_DIR}/../main/fc/legacy_config.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
    ${CMAKE_SOURCE_DIR}/../main/fc/input_table.c
    spec/mocks/stub_control_limits.c
    ${CMAKE_SOURCE_DIR}/../main/control/mixer.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_fc.c
    ${CMAKE_SOURCE_DIR}/../main/fc/hil.c
    ${CMAKE_SOURCE_DIR}/../main/fc/controlrate_profile.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_sensor.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_protocol.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_model.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_candidate.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

target_include_directories(test_calibration PRIVATE
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath)
target_link_libraries(test_calibration fixmath_host m)
target_compile_definitions(test_calibration PRIVATE FAKE_STORAGE_EXTERNAL_MILLIS CONFIG_TARGET_FC_C6_GY87=1)
add_test(NAME test_calibration COMMAND test_calibration)

add_executable(test_sensor_bus
    spec/test_sensor_bus.c
    spec/mocks/fake_clock.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/sensor_bus.c
    ${CMAKE_SOURCE_DIR}/../main/fc/hil.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/mag_cal.c
    ${SENSOR_DRIVER_SOURCES}
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_sensor_bus PRIVATE TEST_MODE FAKE_CLOCK_EXTERNAL_PLATFORM CONFIG_TARGET_FC_C6_GY87=1)
target_link_libraries(test_sensor_bus fixmath_host m)
add_test(NAME test_sensor_bus COMMAND test_sensor_bus)

add_executable(test_rc_modes
    spec/test_rc_modes.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/feature_map.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_rc_modes PRIVATE CONFIG_TARGET_FC_C6_GY87=1)
target_link_libraries(test_rc_modes m)
add_test(NAME test_rc_modes COMMAND test_rc_modes)

add_executable(test_runtime_state
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath/fix16.c
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath/fix16_sqrt.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    spec/test_runtime_state.c
    ${CMAKE_SOURCE_DIR}/../main/control/mixer.c
    ${CMAKE_SOURCE_DIR}/../main/fc/input_table.c
    spec/mocks/stub_control_limits.c
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_conditions.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg.c
    ${CMAKE_SOURCE_DIR}/../main/osd/osd_layouts.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg_registry.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/fc/legacy_config.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/../main/fc/controlrate_profile.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

target_compile_definitions(test_runtime_state PRIVATE CONFIG_TARGET_FC_C6_GY87=1)
target_link_libraries(test_runtime_state fixmath_host m)
add_test(NAME test_runtime_state COMMAND test_runtime_state)

add_executable(test_msp_fc
    spec/test_msp_fc.c
    spec/mocks/fake_rx.c
    spec/fc_log_stub.c
    ${CMAKE_SOURCE_DIR}/../main/nav/safehome.c
    ${CMAKE_SOURCE_DIR}/../main/fc_log.c
    ${CMAKE_SOURCE_DIR}/../main/fc/hil.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_conditions.c
    ${CMAKE_SOURCE_DIR}/../main/fc/legacy_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/feature_map.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_model.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_candidate.c
    ${CMAKE_SOURCE_DIR}/../main/led/led_config.c
    ${CMAKE_SOURCE_DIR}/../main/led/led_strip.c
    spec/mocks/mock_ws2812.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/calibration.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/mag_cal.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_fc.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/fc/hil.c
    ${CMAKE_SOURCE_DIR}/../main/fc/controlrate_profile.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_sensor.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg_registry.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    ${CMAKE_SOURCE_DIR}/../main/nav/waypoint.c
    ${CMAKE_SOURCE_DIR}/../main/nav/mission.c
    ${CMAKE_SOURCE_DIR}/../main/nav/fw_autoland.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath/fix16.c
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath/fix16_sqrt.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_protocol.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

target_include_directories(test_msp_fc PRIVATE
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath)
target_link_libraries(test_msp_fc m)
target_compile_definitions(test_msp_fc PRIVATE CONFIG_TARGET_FC_C6_GY87=1 OUTPUT_SLOT_TEST_HOOKS)
add_test(NAME test_msp_fc COMMAND test_msp_fc)

add_executable(test_rangefinder
    spec/test_rangefinder.c
    spec/mocks/fake_rx.c
    spec/fc_log_stub.c
    ${CMAKE_SOURCE_DIR}/../main/nav/safehome.c
    ${CMAKE_SOURCE_DIR}/../main/fc_log.c
    ${CMAKE_SOURCE_DIR}/../main/fc/hil.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_conditions.c
    ${CMAKE_SOURCE_DIR}/../main/fc/legacy_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/feature_map.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/../main/led/led_config.c
    ${CMAKE_SOURCE_DIR}/../main/led/led_strip.c
    spec/mocks/mock_ws2812.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/calibration.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/mag_cal.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/rangefinder.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/rangefinder_virtual.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/rangefinder_msp.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/rangefinder_fake.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/diagnostics.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_fc.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/fc/controlrate_profile.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_sensor.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg_registry.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    ${CMAKE_SOURCE_DIR}/../main/nav/waypoint.c
    ${CMAKE_SOURCE_DIR}/../main/nav/mission.c
    ${CMAKE_SOURCE_DIR}/../main/nav/fw_autoland.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath/fix16.c
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath/fix16_sqrt.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_protocol.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_model.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_candidate.c
    ${CMAKE_SOURCE_DIR}/../main/fc/input_table.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

target_include_directories(test_rangefinder PRIVATE
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath)
target_link_libraries(test_rangefinder m)
target_compile_definitions(test_rangefinder PRIVATE CONFIG_TARGET_FC_C6_GY87=1 OUTPUT_SLOT_TEST_HOOKS)
add_test(NAME test_rangefinder COMMAND test_rangefinder)

set(CONSOLE_TEST_SOURCES
    spec/fc_console_stub.c
    spec/mocks/fake_storage.c
    ${CMAKE_SOURCE_DIR}/../main/cli/console.c
    ${CMAKE_SOURCE_DIR}/../main/control/mixer.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/fc/input_table.c
    spec/mocks/stub_control_limits.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/calibration.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/mag_cal.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath/fix16.c
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath/fix16_sqrt.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/sensor_bus.c
    ${CMAKE_SOURCE_DIR}/../main/fc/hil.c
    ${SENSOR_DRIVER_SOURCES}
    ${CMAKE_SOURCE_DIR}/../main/sched/scheduler.c
    spec/mocks/mock_i2c.c
    ${CMAKE_SOURCE_DIR}/../main/config/feature_map.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_model.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_candidate.c
    ${CMAKE_SOURCE_DIR}/../main/config/storage.c
    ${CMAKE_SOURCE_DIR}/../main/nav/waypoint.c
    ${CMAKE_SOURCE_DIR}/../main/nav/position.c
    ${CMAKE_SOURCE_DIR}/../main/nav/mission.c
    ${CMAKE_SOURCE_DIR}/../main/nav/fw_autoland.c
    ${CMAKE_SOURCE_DIR}/../main/nav/safehome.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg.c
    ${CMAKE_SOURCE_DIR}/../main/osd/osd_layouts.c
    ${CMAKE_SOURCE_DIR}/../main/led/led_config.c
    ${CMAKE_SOURCE_DIR}/../main/led/led_effect.c
    ${CMAKE_SOURCE_DIR}/../main/led/led_strip.c
    spec/mocks/mock_ws2812.c
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_conditions.c
    ${CMAKE_SOURCE_DIR}/../main/fc/legacy_config.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_fc.c
    ${CMAKE_SOURCE_DIR}/../main/fc/hil.c
    ${CMAKE_SOURCE_DIR}/../main/fc/controlrate_profile.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_sensor.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg_registry.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_protocol.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_serial.c
    ${CMAKE_SOURCE_DIR}/../main/uart/serial_port.c
    spec/mocks/mock_msp_serial_platform.c
    spec/fc_log_stub.c
    ${CMAKE_SOURCE_DIR}/../main/fc_log.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
    ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
)


set(TEST_CONSOLE_SOURCES ${CONSOLE_TEST_SOURCES})
list(REMOVE_ITEM TEST_CONSOLE_SOURCES
    ${CMAKE_SOURCE_DIR}/../main/cli/console.c)
list(APPEND TEST_CONSOLE_SOURCES spec/test_console_router.c)

add_executable(test_console
    spec/test_console.c
    ${TEST_CONSOLE_SOURCES}
)
target_link_libraries(test_console m)
target_include_directories(test_console PRIVATE
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath)
target_compile_definitions(test_console PRIVATE
    "P2_TARGET_NAME=\"TEST\""
    FAKE_STORAGE_EXTERNAL_MILLIS
    PARAM_DEFAULTS_NO_MIXER
    CONFIG_TARGET_FC_C6_GY87=1
    TEST_MODE
    OUTPUT_SLOT_TEST_HOOKS
)
add_test(NAME test_console COMMAND test_console)

add_executable(test_mag_gain_cli
    spec/test_mag_gain_cli.c
    ${CONSOLE_TEST_SOURCES}
)
target_link_libraries(test_mag_gain_cli m)
target_include_directories(test_mag_gain_cli PRIVATE
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath)
target_compile_definitions(test_mag_gain_cli PRIVATE
    "P2_TARGET_NAME=\"TEST\""
    FAKE_STORAGE_EXTERNAL_MILLIS
    CONFIG_TARGET_FC_C6_GY87=1
    TEST_MODE
    OUTPUT_SLOT_TEST_HOOKS
)
add_test(NAME test_mag_gain_cli COMMAND test_mag_gain_cli)

set(PORT_CONFIG_TARGETS
    FC_C6_GY87
    FC_C6_NOGYRO
)

foreach(port_target ${PORT_CONFIG_TARGETS})
    add_executable(test_port_config_${port_target}
            spec/test_port_config.c
        spec/mocks/fake_rx.c
        spec/fc_console_stub.c
        spec/mocks/fake_storage.c
        ${CMAKE_SOURCE_DIR}/../main/cli/console.c
        ${CMAKE_SOURCE_DIR}/../main/sched/scheduler.c
        ${CMAKE_SOURCE_DIR}/../main/control/mixer.c
        ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
        ${CMAKE_SOURCE_DIR}/../main/fc/input_table.c
        spec/mocks/stub_control_limits.c
        ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
        ${CMAKE_SOURCE_DIR}/../main/sensors/calibration.c
        ${CMAKE_SOURCE_DIR}/../main/sensors/mag_cal.c
        ${CMAKE_SOURCE_DIR}/../main/config/feature_map.c
        ${CMAKE_SOURCE_DIR}/../main/config/param.c
        ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
        ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
        ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
        ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
        ${CMAKE_SOURCE_DIR}/../main/pwm/output_model.c
        ${CMAKE_SOURCE_DIR}/../main/pwm/output_candidate.c
    ${CMAKE_SOURCE_DIR}/../main/config/storage.c
    ${CMAKE_SOURCE_DIR}/../main/nav/mission.c
    ${CMAKE_SOURCE_DIR}/../main/nav/fw_autoland.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg.c
    ${CMAKE_SOURCE_DIR}/../main/osd/osd_layouts.c
    ${CMAKE_SOURCE_DIR}/../main/led/led_config.c
    ${CMAKE_SOURCE_DIR}/../main/led/led_effect.c
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_conditions.c
    ${CMAKE_SOURCE_DIR}/../main/fc/legacy_config.c
        ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_fc.c
        ${CMAKE_SOURCE_DIR}/../main/fc/hil.c
        ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_sensor.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg_registry.c
        ${CMAKE_SOURCE_DIR}/../main/fc/controlrate_profile.c
        ${CMAKE_SOURCE_DIR}/../main/control/pid.c
        ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
        ${CMAKE_SOURCE_DIR}/../third_party/libfixmath/fix16.c
        ${CMAKE_SOURCE_DIR}/../third_party/libfixmath/fix16_sqrt.c
        ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_protocol.c
        ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_serial.c
        ${CMAKE_SOURCE_DIR}/../main/uart/serial_port.c
        spec/mocks/mock_msp_serial_platform.c
        ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

    target_link_libraries(test_port_config_${port_target} m)
    target_include_directories(test_port_config_${port_target} PRIVATE
        ${CMAKE_SOURCE_DIR}/../third_party/libfixmath)
    target_compile_definitions(test_port_config_${port_target} PRIVATE
        CONFIG_TARGET_${port_target}=1
        FAKE_STORAGE_EXTERNAL_MILLIS
        CONSOLE_NO_SENSOR_TASKS
    )
    add_test(NAME test_port_config_${port_target}
             COMMAND test_port_config_${port_target})
endforeach()

add_executable(test_serial_config
    spec/test_serial_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

target_compile_definitions(test_serial_config PRIVATE CONFIG_TARGET_FC_C6_GY87=1)
add_test(NAME test_serial_config COMMAND test_serial_config)

add_executable(test_pin_plan
    spec/test_pin_plan.c
    ${CMAKE_SOURCE_DIR}/../main/config/pin_plan.c
    ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

target_compile_definitions(test_pin_plan PRIVATE CONFIG_TARGET_FC_C6_GY87=1)
target_link_libraries(test_pin_plan m)
add_test(NAME test_pin_plan COMMAND test_pin_plan)

add_executable(test_output_candidate
    spec/test_output_candidate.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_candidate.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_include_directories(test_output_candidate PRIVATE ${CMAKE_SOURCE_DIR}/../hw)
target_compile_options(test_output_candidate PRIVATE -Wall -Wextra -Werror)
add_test(NAME test_output_candidate COMMAND test_output_candidate)

add_executable(test_nogyro_defaults
    spec/test_nogyro_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/config/feature_map.c
    ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

target_compile_definitions(test_nogyro_defaults PRIVATE CONFIG_TARGET_FC_C6_NOGYRO=1)
target_compile_options(test_nogyro_defaults PRIVATE -Wall -Wextra -Werror)
add_test(NAME test_nogyro_defaults COMMAND test_nogyro_defaults)

add_executable(test_nogyro_bridge
    spec/test_nogyro_bridge.c
    spec/mocks/mock_serial_platform.c
    ${CMAKE_SOURCE_DIR}/../main/bridge/fc_bridge.c
    ${CMAKE_SOURCE_DIR}/../main/uart/serial_port.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_nogyro_bridge PRIVATE CONFIG_TARGET_FC_C6_NOGYRO=1)
target_compile_options(test_nogyro_bridge PRIVATE -Wall -Wextra -Werror)
add_test(NAME test_nogyro_bridge COMMAND test_nogyro_bridge)

add_executable(test_output_model_nogyro
    spec/test_output_model_nogyro.c
    spec/mocks/mock_pwm.c
    ${CMAKE_SOURCE_DIR}/../esp32c6/hal_pwm.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_model.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_candidate.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/pwm_output.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/../main/rc/rc_output.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
    ${CMAKE_SOURCE_DIR}/../main/control/servo_filter.c
    ${CMAKE_SOURCE_DIR}/../main/rc/failsafe.c
    ${CMAKE_SOURCE_DIR}/../main/fc/input_table.c
    ${CMAKE_SOURCE_DIR}/../main/control/mixer.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    ${CMAKE_SOURCE_DIR}/../main/config/feature_map.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg.c
    ${CMAKE_SOURCE_DIR}/../main/osd/osd_layouts.c
    ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_conditions.c
    ${CMAKE_SOURCE_DIR}/../main/fc/legacy_config.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

target_include_directories(test_output_model_nogyro PRIVATE
    ${CMAKE_SOURCE_DIR}/spec/mocks/esp_idf_stub)
target_compile_definitions(test_output_model_nogyro PRIVATE CONFIG_TARGET_FC_C6_NOGYRO=1)
target_compile_options(test_output_model_nogyro PRIVATE -Wall -Wextra -Werror)
target_link_libraries(test_output_model_nogyro fixmath_host m)
add_test(NAME test_output_model_nogyro COMMAND test_output_model_nogyro)

add_executable(test_nogyro_arming
    spec/test_nogyro_arming.c
    spec/mocks/mock_pwm.c
    ${CMAKE_SOURCE_DIR}/../esp32c6/hal_pwm.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_model.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_candidate.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/pwm_output.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/../main/rc/rc_output.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
    ${CMAKE_SOURCE_DIR}/../main/control/servo_filter.c
    ${CMAKE_SOURCE_DIR}/../main/rc/failsafe.c
    ${CMAKE_SOURCE_DIR}/../main/fc/input_table.c
    ${CMAKE_SOURCE_DIR}/../main/control/mixer.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    ${CMAKE_SOURCE_DIR}/../main/config/feature_map.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg.c
    ${CMAKE_SOURCE_DIR}/../main/osd/osd_layouts.c
    ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_conditions.c
    ${CMAKE_SOURCE_DIR}/../main/fc/legacy_config.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

target_include_directories(test_nogyro_arming PRIVATE
    ${CMAKE_SOURCE_DIR}/spec/mocks/esp_idf_stub)
target_compile_definitions(test_nogyro_arming PRIVATE
    CONFIG_TARGET_FC_C6_NOGYRO=1)
target_compile_options(test_nogyro_arming PRIVATE -Wall -Wextra -Werror)
target_link_libraries(test_nogyro_arming fixmath_host m)
add_test(NAME test_nogyro_arming COMMAND test_nogyro_arming)

add_executable(test_nogyro_led
    spec/test_nogyro_led.c
    spec/mocks/mock_gpio_led.c
    spec/mocks/mock_ws2812.c
    spec/mocks/mock_pwm.c
    ${CMAKE_SOURCE_DIR}/../esp32c6/hal_pwm.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_model.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_candidate.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/pwm_output.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/../main/rc/rc_output.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
    ${CMAKE_SOURCE_DIR}/../main/control/servo_filter.c
    ${CMAKE_SOURCE_DIR}/../main/rc/failsafe.c
    ${CMAKE_SOURCE_DIR}/../main/fc/input_table.c
    ${CMAKE_SOURCE_DIR}/../main/control/mixer.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    ${CMAKE_SOURCE_DIR}/../main/config/feature_map.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg.c
    ${CMAKE_SOURCE_DIR}/../main/osd/osd_layouts.c
    ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_conditions.c
    ${CMAKE_SOURCE_DIR}/../main/fc/legacy_config.c
    ${CMAKE_SOURCE_DIR}/../main/led/led_config.c
    ${CMAKE_SOURCE_DIR}/../main/led/led_strip.c
    ${CMAKE_SOURCE_DIR}/../main/led/status_led.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

target_include_directories(test_nogyro_led PRIVATE
    ${CMAKE_SOURCE_DIR}/spec/mocks/esp_idf_stub)
target_compile_definitions(test_nogyro_led PRIVATE CONFIG_TARGET_FC_C6_NOGYRO=1)
target_compile_options(test_nogyro_led PRIVATE -Wall -Wextra -Werror)
target_link_libraries(test_nogyro_led fixmath_host m)
add_test(NAME test_nogyro_led COMMAND test_nogyro_led)

add_executable(test_nogyro_resource
    spec/test_nogyro_resource.c
    ${CONSOLE_TEST_SOURCES}
)
target_link_libraries(test_nogyro_resource m)
target_include_directories(test_nogyro_resource PRIVATE
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath)
target_compile_definitions(test_nogyro_resource PRIVATE
    "P2_TARGET_NAME=\"TEST\""
    FAKE_STORAGE_EXTERNAL_MILLIS
    CONFIG_TARGET_FC_C6_NOGYRO=1
    TEST_MODE
    OUTPUT_SLOT_TEST_HOOKS
)
add_test(NAME test_nogyro_resource COMMAND test_nogyro_resource)

add_executable(test_s3_resource
    spec/test_s3_resource.c
    ${CONSOLE_TEST_SOURCES}
)
target_link_libraries(test_s3_resource m)
target_include_directories(test_s3_resource PRIVATE
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath)
target_compile_definitions(test_s3_resource PRIVATE
    "P2_TARGET_NAME=\"TEST\""
    FAKE_STORAGE_EXTERNAL_MILLIS
    CONFIG_TARGET_FC_S3_GY87=1
    TEST_MODE
    OUTPUT_SLOT_TEST_HOOKS
)
add_test(NAME test_s3_resource COMMAND test_s3_resource)

add_executable(test_gy87_resource
    spec/test_gy87_resource.c
    ${CONSOLE_TEST_SOURCES}
)
target_link_libraries(test_gy87_resource m)
target_include_directories(test_gy87_resource PRIVATE
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath)
target_compile_definitions(test_gy87_resource PRIVATE
    "P2_TARGET_NAME=\"TEST\""
    FAKE_STORAGE_EXTERNAL_MILLIS
    CONFIG_TARGET_FC_C6_GY87=1
    TEST_MODE
    OUTPUT_SLOT_TEST_HOOKS
)
add_test(NAME test_gy87_resource COMMAND test_gy87_resource)

add_executable(test_msp_fc_nogyro
    spec/test_msp_fc_nogyro.c
    spec/mocks/fake_rx.c
    spec/fc_log_stub.c
    ${CMAKE_SOURCE_DIR}/../main/nav/safehome.c
    ${CMAKE_SOURCE_DIR}/../main/fc_log.c
    ${CMAKE_SOURCE_DIR}/../main/fc/hil.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_conditions.c
    ${CMAKE_SOURCE_DIR}/../main/fc/legacy_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/feature_map.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_model.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_candidate.c
    ${CMAKE_SOURCE_DIR}/../main/led/led_config.c
    ${CMAKE_SOURCE_DIR}/../main/led/led_strip.c
    spec/mocks/mock_ws2812.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/calibration.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/mag_cal.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_fc.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/fc/hil.c
    ${CMAKE_SOURCE_DIR}/../main/fc/controlrate_profile.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_sensor.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg_registry.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    ${CMAKE_SOURCE_DIR}/../main/nav/waypoint.c
    ${CMAKE_SOURCE_DIR}/../main/nav/mission.c
    ${CMAKE_SOURCE_DIR}/../main/nav/fw_autoland.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath/fix16.c
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath/fix16_sqrt.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_protocol.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

target_include_directories(test_msp_fc_nogyro PRIVATE
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath)
target_link_libraries(test_msp_fc_nogyro m)
target_compile_definitions(test_msp_fc_nogyro PRIVATE
    CONFIG_TARGET_FC_C6_NOGYRO=1 OUTPUT_SLOT_TEST_HOOKS)
add_test(NAME test_msp_fc_nogyro COMMAND test_msp_fc_nogyro)

add_executable(test_msp_fc_s3
    spec/test_msp_fc_s3.c
    spec/mocks/fake_rx.c
    spec/fc_log_stub.c
    ${CMAKE_SOURCE_DIR}/../main/nav/safehome.c
    ${CMAKE_SOURCE_DIR}/../main/fc_log.c
    ${CMAKE_SOURCE_DIR}/../main/fc/hil.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_conditions.c
    ${CMAKE_SOURCE_DIR}/../main/fc/legacy_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/feature_map.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_model.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_candidate.c
    ${CMAKE_SOURCE_DIR}/../main/led/led_config.c
    ${CMAKE_SOURCE_DIR}/../main/led/led_strip.c
    spec/mocks/mock_ws2812.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/calibration.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/mag_cal.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_fc.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/fc/hil.c
    ${CMAKE_SOURCE_DIR}/../main/fc/controlrate_profile.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_sensor.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg_registry.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    ${CMAKE_SOURCE_DIR}/../main/nav/waypoint.c
    ${CMAKE_SOURCE_DIR}/../main/nav/mission.c
    ${CMAKE_SOURCE_DIR}/../main/nav/fw_autoland.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath/fix16.c
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath/fix16_sqrt.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_protocol.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

target_include_directories(test_msp_fc_s3 PRIVATE
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath)
target_link_libraries(test_msp_fc_s3 m)
target_compile_definitions(test_msp_fc_s3 PRIVATE
    CONFIG_TARGET_FC_S3_GY87=1 OUTPUT_SLOT_TEST_HOOKS)
add_test(NAME test_msp_fc_s3 COMMAND test_msp_fc_s3)

add_executable(test_nogyro_storage
    spec/test_nogyro_storage.c
    spec/mocks/fake_storage.c
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath/fix16.c
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath/fix16_sqrt.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    ${CMAKE_SOURCE_DIR}/../main/control/mixer.c
    ${CMAKE_SOURCE_DIR}/../main/config/storage.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg_registry.c
    ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/feature_map.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_model.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_candidate.c
    ${CMAKE_SOURCE_DIR}/../main/led/led_config.c
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_conditions.c
    ${CMAKE_SOURCE_DIR}/../main/fc/legacy_config.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/fc/input_table.c
    ${CMAKE_SOURCE_DIR}/../main/nav/mission.c
    ${CMAKE_SOURCE_DIR}/../main/osd/osd_layouts.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

target_compile_definitions(test_nogyro_storage PRIVATE CONFIG_TARGET_FC_C6_NOGYRO=1)
target_compile_options(test_nogyro_storage PRIVATE -Wall -Wextra -Werror)
target_link_libraries(test_nogyro_storage fixmath_host m)
add_test(NAME test_nogyro_storage COMMAND test_nogyro_storage)

add_executable(test_output_model_legacy_FC_C6_GY87
    spec/test_output_model_legacy.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_model.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_candidate.c
    ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/control/mixer.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    ${CMAKE_SOURCE_DIR}/../main/config/feature_map.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg.c
    ${CMAKE_SOURCE_DIR}/../main/osd/osd_layouts.c
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_conditions.c
    ${CMAKE_SOURCE_DIR}/../main/fc/legacy_config.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
    ${CMAKE_SOURCE_DIR}/../main/fc/input_table.c
    ${CMAKE_SOURCE_DIR}/../main/fc/controlrate_profile.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/spec/mocks/stub_control_limits.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

target_compile_definitions(test_output_model_legacy_FC_C6_GY87 PRIVATE
    CONFIG_TARGET_FC_C6_GY87=1)
target_compile_options(test_output_model_legacy_FC_C6_GY87 PRIVATE
    -Wall -Wextra -Werror)
target_link_libraries(test_output_model_legacy_FC_C6_GY87 fixmath_host m)
add_test(NAME test_output_model_legacy_FC_C6_GY87
         COMMAND test_output_model_legacy_FC_C6_GY87)

add_executable(test_output_model_legacy_FC_S3_GY87
    spec/test_output_model_legacy.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_model.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_candidate.c
    ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/control/mixer.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    ${CMAKE_SOURCE_DIR}/../main/config/feature_map.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg.c
    ${CMAKE_SOURCE_DIR}/../main/osd/osd_layouts.c
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_conditions.c
    ${CMAKE_SOURCE_DIR}/../main/fc/legacy_config.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
    ${CMAKE_SOURCE_DIR}/../main/fc/input_table.c
    ${CMAKE_SOURCE_DIR}/../main/fc/controlrate_profile.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/spec/mocks/stub_control_limits.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

target_compile_definitions(test_output_model_legacy_FC_S3_GY87 PRIVATE
    CONFIG_TARGET_FC_S3_GY87=1)
target_compile_options(test_output_model_legacy_FC_S3_GY87 PRIVATE
    -Wall -Wextra -Werror)
target_link_libraries(test_output_model_legacy_FC_S3_GY87 fixmath_host m)
add_test(NAME test_output_model_legacy_FC_S3_GY87
         COMMAND test_output_model_legacy_FC_S3_GY87)

set(CANDIDATE_TARGETS
    FC_C6_GY87
    FC_S3_GY87
)
foreach(candidate_target ${CANDIDATE_TARGETS})
    add_executable(test_candidate_targets_${candidate_target}
        spec/test_candidate_targets.c
        spec/mocks/mock_gpio_led.c
        spec/mocks/mock_ws2812.c
        spec/mocks/mock_pwm.c
        ${CMAKE_SOURCE_DIR}/../esp32c6/hal_pwm.c
        ${CMAKE_SOURCE_DIR}/../main/pwm/output_model.c
        ${CMAKE_SOURCE_DIR}/../main/pwm/output_candidate.c
        ${CMAKE_SOURCE_DIR}/../main/pwm/pwm_output.c
        ${CMAKE_SOURCE_DIR}/../main/sensors/adc.c
        ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
        ${CMAKE_SOURCE_DIR}/../main/rc/rc_output.c
        ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
        ${CMAKE_SOURCE_DIR}/../main/control/servo_filter.c
        ${CMAKE_SOURCE_DIR}/../main/rc/failsafe.c
        ${CMAKE_SOURCE_DIR}/../main/fc/input_table.c
        ${CMAKE_SOURCE_DIR}/../main/control/mixer.c
        ${CMAKE_SOURCE_DIR}/../main/control/pid.c
        ${CMAKE_SOURCE_DIR}/../main/config/feature_map.c
        ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
        ${CMAKE_SOURCE_DIR}/../main/config/pg.c
        ${CMAKE_SOURCE_DIR}/../main/osd/osd_layouts.c
        ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
        ${CMAKE_SOURCE_DIR}/../main/config/param.c
        ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
        ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
        ${CMAKE_SOURCE_DIR}/../main/fc/logic_conditions.c
        ${CMAKE_SOURCE_DIR}/../main/fc/legacy_config.c
        ${CMAKE_SOURCE_DIR}/../main/led/led_config.c
        ${CMAKE_SOURCE_DIR}/../main/led/led_strip.c
        ${CMAKE_SOURCE_DIR}/../main/led/status_led.c
        ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
        ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

    target_include_directories(test_candidate_targets_${candidate_target} PRIVATE
        ${CMAKE_SOURCE_DIR}/spec/mocks/esp_idf_stub)
    target_compile_definitions(test_candidate_targets_${candidate_target} PRIVATE
        CONFIG_TARGET_${candidate_target}=1)
    target_compile_options(test_candidate_targets_${candidate_target} PRIVATE
        -Wall -Wextra -Werror)
    target_link_libraries(test_candidate_targets_${candidate_target}
        fixmath_host m)
    add_test(NAME test_candidate_targets_${candidate_target}
             COMMAND test_candidate_targets_${candidate_target})
endforeach()

add_executable(test_serial_port
    spec/test_serial_port.c
    spec/mocks/mock_serial_platform.c
    ${CMAKE_SOURCE_DIR}/../main/uart/serial_port.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_options(test_serial_port PRIVATE -Wall -Wextra -Werror)
add_test(NAME test_serial_port COMMAND test_serial_port)

add_executable(test_ble_window
    spec/test_ble_window.c
    ${CMAKE_SOURCE_DIR}/../main/ble/ble_window.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_options(test_ble_window PRIVATE -Wall -Wextra -Werror)
add_test(NAME test_ble_window COMMAND test_ble_window)

add_executable(test_serial_ble
    spec/test_serial_ble.c
    spec/mocks/mock_serial_platform.c
    ${CMAKE_SOURCE_DIR}/../main/uart/serial_port.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_options(test_serial_ble PRIVATE -Wall -Wextra -Werror)
add_test(NAME test_serial_ble COMMAND test_serial_ble)

add_executable(test_lp_ring
    spec/test_lp_ring.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_include_directories(test_lp_ring PRIVATE
    ${CMAKE_SOURCE_DIR}/../esp32c6)
target_compile_options(test_lp_ring PRIVATE -Wall -Wextra -Werror)
add_test(NAME test_lp_ring COMMAND test_lp_ring)

add_executable(test_esc_sensor
    spec/test_esc_sensor.c
    spec/mocks/fake_clock.c
    spec/mocks/mock_serial_platform.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/esc_sensor.c
    ${CMAKE_SOURCE_DIR}/../main/uart/serial_port.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_options(test_esc_sensor PRIVATE -Wall -Wextra -Werror)
target_compile_definitions(test_esc_sensor PRIVATE TEST_MODE CONFIG_TARGET_FC_C6_GY87=1)
target_link_libraries(test_esc_sensor m)
add_test(NAME test_esc_sensor COMMAND test_esc_sensor)

add_executable(test_esc_sensor_poles
    spec/test_esc_sensor_poles.c
    spec/mocks/fake_clock.c
    spec/mocks/mock_serial_platform.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/esc_sensor.c
    ${CMAKE_SOURCE_DIR}/../main/uart/serial_port.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_options(test_esc_sensor_poles PRIVATE -Wall -Wextra -Werror)
target_compile_definitions(test_esc_sensor_poles PRIVATE TEST_MODE CONFIG_TARGET_FC_C6_GY87=1)
target_link_libraries(test_esc_sensor_poles m)
add_test(NAME test_esc_sensor_poles COMMAND test_esc_sensor_poles)

add_executable(test_param
    spec/test_param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_param PRIVATE CONFIG_TARGET_FC_C6_GY87=1)
add_test(NAME test_param COMMAND test_param)

add_executable(test_param_inav_index
    spec/test_param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
add_test(NAME test_param_inav_index COMMAND test_param_inav_index)

add_test(NAME param_inav_index_check
         COMMAND ${Python3_EXECUTABLE}
                 ${CMAKE_SOURCE_DIR}/../tools/param_inav_index_check.py)

add_test(NAME check_mag_metadata
         COMMAND ${Python3_EXECUTABLE}
                 ${CMAKE_SOURCE_DIR}/../tools/check_mag_metadata.py)

add_test(NAME check_deviations
         COMMAND ${Python3_EXECUTABLE}
                 ${CMAKE_SOURCE_DIR}/../tools/tests/test_check_deviations.py)

add_test(NAME check_target_port_bindings
         COMMAND ${Python3_EXECUTABLE}
                 ${CMAKE_SOURCE_DIR}/../tools/tests/test_no_target_port_bindings.py)

add_executable(test_features
    spec/test_features.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/../main/beep/feature_config.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

target_compile_definitions(test_features PRIVATE CONFIG_TARGET_FC_C6_GY87=1)
add_test(NAME test_features COMMAND test_features)

add_executable(test_status_led
    spec/test_status_led.c
    spec/mocks/mock_gpio_led.c
    ${CMAKE_SOURCE_DIR}/../main/led/status_led.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
)
add_test(NAME test_status_led COMMAND test_status_led)

add_executable(test_led_strip
    spec/test_led_strip.c
    spec/mocks/mock_ws2812.c
    spec/mocks/stub_control_limits.c
    ${CMAKE_SOURCE_DIR}/../main/led/led_strip.c
    ${CMAKE_SOURCE_DIR}/../main/led/led_config.c
    ${CMAKE_SOURCE_DIR}/../main/led/led_effect.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_model.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_candidate.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/../main/control/mixer.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    ${CMAKE_SOURCE_DIR}/../main/config/feature_map.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg.c
    ${CMAKE_SOURCE_DIR}/../main/osd/osd_layouts.c
    ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_conditions.c
    ${CMAKE_SOURCE_DIR}/../main/fc/legacy_config.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
    ${CMAKE_SOURCE_DIR}/../main/fc/input_table.c
    ${CMAKE_SOURCE_DIR}/../main/fc/controlrate_profile.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

target_compile_options(test_led_strip PRIVATE -Wall -Wextra -Werror)
target_compile_definitions(test_led_strip PRIVATE CONFIG_TARGET_FC_C6_GY87=1)
target_link_libraries(test_led_strip fixmath_host m -Wl,--wrap=paramGet)
add_test(NAME test_led_strip COMMAND test_led_strip)

add_executable(test_quat
    spec/test_quat.c
    ${CMAKE_SOURCE_DIR}/spec/mocks/float_ref.c
    ${CMAKE_SOURCE_DIR}/../main/attitude/quat.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_link_libraries(test_quat fixmath_host m)
add_test(NAME test_quat COMMAND test_quat)

add_executable(test_mahony
    spec/test_mahony.c
    ${CMAKE_SOURCE_DIR}/spec/mocks/float_ref.c
    ${CMAKE_SOURCE_DIR}/../main/attitude/mahony.c
    ${CMAKE_SOURCE_DIR}/../main/attitude/quat.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/../main/math/attitude_math.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_link_libraries(test_mahony fixmath_host m)
add_test(NAME test_mahony COMMAND test_mahony)

add_executable(test_attitude
    spec/test_attitude.c
    spec/mocks/mock_i2c.c
    spec/mocks/fake_clock.c
    ${CMAKE_SOURCE_DIR}/../main/attitude/attitude.c
    ${CMAKE_SOURCE_DIR}/../main/attitude/gyro_analysis.c
    ${CMAKE_SOURCE_DIR}/../main/attitude/mahony.c
    ${CMAKE_SOURCE_DIR}/../main/attitude/quat.c
    ${CMAKE_SOURCE_DIR}/../main/math/fft_q15.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/../main/math/attitude_math.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/sensor_bus.c
    ${CMAKE_SOURCE_DIR}/../main/fc/hil.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/mag_cal.c
    ${SENSOR_DRIVER_SOURCES}
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_attitude PRIVATE TEST_MODE FAKE_CLOCK_EXTERNAL_PLATFORM CONFIG_TARGET_FC_C6_GY87=1)
target_link_libraries(test_attitude fixmath_host m)
add_test(NAME test_attitude COMMAND test_attitude)

add_executable(test_pid
    spec/test_pid.c
    ${CMAKE_SOURCE_DIR}/spec/mocks/float_ref.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_link_libraries(test_pid fixmath_host m)
add_test(NAME test_pid COMMAND test_pid)

add_executable(test_mixer
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath/fix16.c
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath/fix16_sqrt.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    spec/test_mixer.c
    spec/mocks/fake_rx.c
    ${CMAKE_SOURCE_DIR}/../main/control/mixer.c
    ${CMAKE_SOURCE_DIR}/../main/config/feature_map.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/fc/input_table.c
    spec/mocks/stub_control_limits.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg.c
    ${CMAKE_SOURCE_DIR}/../main/osd/osd_layouts.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
    # mixer.c calls logicConditionGetValue()/legacy config accessors; link them.
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_conditions.c
    ${CMAKE_SOURCE_DIR}/../main/fc/legacy_config.c
    ${CMAKE_SOURCE_DIR}/../main/fc/controlrate_profile.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

target_compile_definitions(test_mixer PRIVATE TEST_MODE CONFIG_TARGET_FC_C6_GY87=1 OUTPUT_SLOT_TEST_HOOKS)
target_link_libraries(test_mixer fixmath_host m)
add_test(NAME test_mixer COMMAND test_mixer)

add_executable(test_servo_filter
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath/fix16.c
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath/fix16_sqrt.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/../main/control/servo_filter.c
    spec/test_servo_filter.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_link_libraries(test_servo_filter fixmath_host m)
add_test(NAME test_servo_filter COMMAND test_servo_filter)

add_executable(test_servo_autotrim
    spec/test_servo_autotrim.c
    spec/mocks/fake_clock.c
    spec/mocks/fake_storage.c
    spec/mocks/stub_control_limits.c
    ${CMAKE_SOURCE_DIR}/../main/control/servo_autotrim.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    ${CMAKE_SOURCE_DIR}/../main/control/mixer.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/fc/input_table.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
    ${CMAKE_SOURCE_DIR}/../main/fc/hil.c
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_conditions.c
    ${CMAKE_SOURCE_DIR}/../main/fc/legacy_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/storage.c
    ${CMAKE_SOURCE_DIR}/../main/nav/mission.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg.c
    ${CMAKE_SOURCE_DIR}/../main/config/feature_map.c
    ${CMAKE_SOURCE_DIR}/../main/osd/osd_layouts.c
    ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/../main/led/led_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/fc/controlrate_profile.c
    ${CMAKE_SOURCE_DIR}/../main/math/rc_curves.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_model.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_candidate.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

target_compile_definitions(test_servo_autotrim PRIVATE
    CONFIG_TARGET_FC_C6_GY87=1
    TEST_MODE
    OUTPUT_SLOT_TEST_HOOKS
    FAKE_STORAGE_EXTERNAL_MILLIS)
target_link_libraries(test_servo_autotrim fixmath_host m)
add_test(NAME test_servo_autotrim COMMAND test_servo_autotrim)

add_executable(test_storage
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath/fix16.c
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath/fix16_sqrt.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    spec/test_storage.c
    spec/mocks/fake_rx.c
    spec/mocks/fake_storage.c
    ${CMAKE_SOURCE_DIR}/../main/config/storage.c
    ${CMAKE_SOURCE_DIR}/../main/nav/mission.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg.c
    ${CMAKE_SOURCE_DIR}/../main/osd/osd_layouts.c
    ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/../main/led/led_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_conditions.c
    ${CMAKE_SOURCE_DIR}/../main/fc/legacy_config.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_model.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_candidate.c
    ${CMAKE_SOURCE_DIR}/../main/control/mixer.c
    ${CMAKE_SOURCE_DIR}/../main/config/feature_map.c
    ${CMAKE_SOURCE_DIR}/../main/fc/input_table.c
    ${CMAKE_SOURCE_DIR}/../main/fc/controlrate_profile.c
    ${CMAKE_SOURCE_DIR}/spec/mocks/stub_control_limits.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

target_compile_definitions(test_storage PRIVATE CONFIG_TARGET_FC_C6_GY87=1)
add_test(NAME test_storage COMMAND test_storage)

add_executable(test_logic_conditions
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath/fix16.c
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath/fix16_sqrt.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    spec/test_logic_conditions.c
    spec/mocks/fake_clock.c
    spec/mocks/fake_rx.c
    spec/mocks/mock_pwm.c
    spec/mocks/stub_control_limits.c
    spec/fc_log_stub.c
    ${CMAKE_SOURCE_DIR}/../main/fc_log.c
    ${CMAKE_SOURCE_DIR}/../esp32c6/hal_pwm.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/pwm_output.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_conditions.c
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_condition_engine.c
    ${CMAKE_SOURCE_DIR}/../main/fc/legacy_config.c
    ${CMAKE_SOURCE_DIR}/../main/fc/controlrate_profile.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
    ${CMAKE_SOURCE_DIR}/../main/rc/rc_output.c
    ${CMAKE_SOURCE_DIR}/../main/control/servo_filter.c
    ${CMAKE_SOURCE_DIR}/../main/rc/failsafe.c
    ${CMAKE_SOURCE_DIR}/../main/fc/input_table.c
    ${CMAKE_SOURCE_DIR}/../main/control/mixer.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg.c
    ${CMAKE_SOURCE_DIR}/../main/osd/osd_layouts.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_model.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_candidate.c
    ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

target_compile_definitions(test_logic_conditions PRIVATE
    CONFIG_TARGET_FC_C6_GY87=1 TEST_MODE)
target_include_directories(test_logic_conditions PRIVATE
    ${CMAKE_SOURCE_DIR}/spec/mocks/esp_idf_stub)
target_link_libraries(test_logic_conditions fixmath_host m)
add_test(NAME test_logic_conditions COMMAND test_logic_conditions)

set(LINK_GUARD_SOURCES
    spec/mocks/fake_clock.c
    spec/mocks/mock_pwm.c
    spec/mocks/stub_control_limits.c
    spec/fc_log_stub.c
    ${CMAKE_SOURCE_DIR}/../main/fc_log.c
    ${CMAKE_SOURCE_DIR}/../esp32c6/hal_pwm.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/pwm_output.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_model.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_candidate.c
    ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/feature_map.c
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_conditions.c
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_condition_engine.c
    ${CMAKE_SOURCE_DIR}/../main/fc/legacy_config.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
    ${CMAKE_SOURCE_DIR}/../main/rc/rc_output.c
    ${CMAKE_SOURCE_DIR}/../main/control/servo_filter.c
    ${CMAKE_SOURCE_DIR}/../main/rc/failsafe.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/fc/input_table.c
    ${CMAKE_SOURCE_DIR}/../main/control/mixer.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg.c
    ${CMAKE_SOURCE_DIR}/../main/osd/osd_layouts.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
    ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
)

add_executable(link_guard_probe EXCLUDE_FROM_ALL
    spec/test_link_guard.c
    ${LINK_GUARD_SOURCES})
target_compile_definitions(link_guard_probe PRIVATE
    CONFIG_TARGET_FC_C6_GY87=1 TEST_MODE)
target_include_directories(link_guard_probe PRIVATE
    ${CMAKE_SOURCE_DIR}/spec/mocks/esp_idf_stub)
target_link_libraries(link_guard_probe fixmath_host m)
add_test(NAME test_link_guard
         COMMAND ${CMAKE_COMMAND} -DPROBE=link_guard_probe
                 -P ${CMAKE_SOURCE_DIR}/spec/run_link_guard.cmake)

add_executable(test_rc_output
    spec/test_rc_output.c
    spec/mocks/mock_pwm.c
    ${CMAKE_SOURCE_DIR}/../esp32c6/hal_pwm.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/pwm_output.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
    ${CMAKE_SOURCE_DIR}/../main/rc/rc_output.c
    ${CMAKE_SOURCE_DIR}/../main/control/servo_filter.c
    ${CMAKE_SOURCE_DIR}/../main/rc/failsafe.c
    ${CMAKE_SOURCE_DIR}/../main/fc/input_table.c
    ${CMAKE_SOURCE_DIR}/../main/control/level_trim.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid_autotune.c
    ${CMAKE_SOURCE_DIR}/../main/control/control.c
    ${CMAKE_SOURCE_DIR}/../main/fc/controlrate_profile.c
    ${CMAKE_SOURCE_DIR}/../main/math/rc_curves.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    ${CMAKE_SOURCE_DIR}/../main/control/mixer.c
    ${CMAKE_SOURCE_DIR}/../main/config/feature_map.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg.c
    ${CMAKE_SOURCE_DIR}/../main/osd/osd_layouts.c
    ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/pin_plan.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/sbus/sbus_output.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/sbus/sbus.c
    ${CMAKE_SOURCE_DIR}/../main/uart/serial_port.c
    spec/mocks/mock_serial_platform.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    # mixer.c calls logicConditionGetValue()/legacy config accessors; link them.
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_conditions.c
    ${CMAKE_SOURCE_DIR}/../main/fc/legacy_config.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_model.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_candidate.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

target_include_directories(test_rc_output PRIVATE ${CMAKE_SOURCE_DIR}/spec/mocks/esp_idf_stub)
target_compile_definitions(test_rc_output PRIVATE CONFIG_TARGET_FC_C6_GY87=1 OUTPUT_SLOT_TEST_HOOKS PIN_PLAN_TEST_HOOKS)
target_link_libraries(test_rc_output fixmath_host m)
add_test(NAME test_rc_output COMMAND test_rc_output)

# HIL receiver-to-arm path: real rx/rx.c HIL branch + failsafe + O3 output.
add_executable(test_hil_arming
    spec/test_hil_arming.c
    spec/mocks/mock_pwm.c
    spec/mocks/fake_uart.c
    spec/fc_log_stub.c
    ${CMAKE_SOURCE_DIR}/../main/fc_log.c
    ${CMAKE_SOURCE_DIR}/../esp32c6/hal_pwm.c
    ${CMAKE_SOURCE_DIR}/../main/fc/hil.c
    ${CMAKE_SOURCE_DIR}/../main/rx/rx.c
    ${CMAKE_SOURCE_DIR}/../main/rx/rx_crsf.c
    ${CMAKE_SOURCE_DIR}/../main/rx/rx_ibus.c
    ${CMAKE_SOURCE_DIR}/../main/rx/rx_sbus.c
    ${CMAKE_SOURCE_DIR}/../main/rx/rx_jetiexbus.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/crsf/crsf_protocol.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/ibus/ibus_slave.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/jeti/jeti_exbus_protocol.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/pwm_output.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
    ${CMAKE_SOURCE_DIR}/../main/rc/rc_output.c
    ${CMAKE_SOURCE_DIR}/../main/control/servo_filter.c
    ${CMAKE_SOURCE_DIR}/../main/rc/failsafe.c
    ${CMAKE_SOURCE_DIR}/../main/fc/input_table.c
    ${CMAKE_SOURCE_DIR}/../main/control/level_trim.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid_autotune.c
    ${CMAKE_SOURCE_DIR}/../main/control/control.c
    ${CMAKE_SOURCE_DIR}/../main/fc/controlrate_profile.c
    ${CMAKE_SOURCE_DIR}/../main/math/rc_curves.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    ${CMAKE_SOURCE_DIR}/../main/control/mixer.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg.c
    ${CMAKE_SOURCE_DIR}/../main/osd/osd_layouts.c
    ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/pin_plan.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/sbus/sbus_output.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/sbus/sbus.c
    ${CMAKE_SOURCE_DIR}/../main/uart/serial_port.c
    ${CMAKE_SOURCE_DIR}/spec/mocks/mock_serial_platform.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_conditions.c
    ${CMAKE_SOURCE_DIR}/../main/fc/legacy_config.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_model.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_candidate.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

target_include_directories(test_hil_arming PRIVATE
    ${CMAKE_SOURCE_DIR}/spec/mocks/esp_idf_stub)
target_compile_definitions(test_hil_arming PRIVATE
    CONFIG_TARGET_FC_C6_GY87=1 OUTPUT_SLOT_TEST_HOOKS PIN_PLAN_TEST_HOOKS)
target_link_libraries(test_hil_arming fixmath_host m)
add_test(NAME test_hil_arming COMMAND test_hil_arming)

add_executable(test_ibus_master_service
    spec/test_ibus_master_service.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/ibus/ibus_master_service.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
add_test(NAME test_ibus_master_service COMMAND test_ibus_master_service)

add_executable(test_fc_bridge
    spec/test_fc_bridge.c
    spec/mocks/mock_serial_platform.c
    ${CMAKE_SOURCE_DIR}/../main/bridge/fc_bridge.c
    ${CMAKE_SOURCE_DIR}/../main/uart/serial_port.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_fc_bridge PRIVATE TEST_MODE)
add_test(NAME test_fc_bridge COMMAND test_fc_bridge)

add_executable(test_fc_bridge_airspeed
    spec/test_fc_bridge_airspeed.c
    spec/mocks/mock_serial_platform.c
    ${CMAKE_SOURCE_DIR}/../main/bridge/fc_bridge.c
    ${CMAKE_SOURCE_DIR}/../main/bridge/msp_to_crsf.c
    ${CMAKE_SOURCE_DIR}/../main/bridge/msp_to_crsf_compat.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_sensor.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_protocol.c
    ${CMAKE_SOURCE_DIR}/../main/fc/hil.c
    ${CMAKE_SOURCE_DIR}/../main/uart/serial_port.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_link_libraries(test_fc_bridge_airspeed fixmath_host m)
target_compile_definitions(test_fc_bridge_airspeed PRIVATE
    CONFIG_TARGET_FC_C6_GY87=1)
add_test(NAME test_fc_bridge_airspeed COMMAND test_fc_bridge_airspeed)

add_executable(test_crsf_telem
    spec/test_crsf_telem.c
    spec/mocks/mock_serial_platform.c
    ${CMAKE_SOURCE_DIR}/../main/telemetry/crsf_telem.c
    ${CMAKE_SOURCE_DIR}/../main/telemetry/crsf_telem_compat.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/crsf/crsf_protocol.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/crsf/crsf_protocol_compat.c
    ${CMAKE_SOURCE_DIR}/../main/uart/serial_port.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
add_test(NAME test_crsf_telem COMMAND test_crsf_telem)

add_executable(test_failsafe
    spec/test_failsafe.c
    spec/mocks/fake_clock.c
    ${CMAKE_SOURCE_DIR}/../main/rc/failsafe.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_failsafe PRIVATE CONFIG_TARGET_FC_C6_GY87=1 TEST_MODE)
add_test(NAME test_failsafe COMMAND test_failsafe)

add_executable(test_control
    spec/test_control.c
    spec/mocks/fake_rx.c
    spec/mocks/mock_pwm.c
    spec/mocks/fake_clock.c
    ${CMAKE_SOURCE_DIR}/../esp32c6/hal_pwm.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/pwm_output.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
    ${CMAKE_SOURCE_DIR}/../main/rc/rc_output.c
    ${CMAKE_SOURCE_DIR}/../main/control/servo_filter.c
    ${CMAKE_SOURCE_DIR}/../main/rc/failsafe.c
    ${CMAKE_SOURCE_DIR}/../main/fc/input_table.c
    ${CMAKE_SOURCE_DIR}/../main/control/level_trim.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid_autotune.c
    ${CMAKE_SOURCE_DIR}/../main/control/control.c
    ${CMAKE_SOURCE_DIR}/../main/fc/controlrate_profile.c
    ${CMAKE_SOURCE_DIR}/../main/fc/hil.c
    ${CMAKE_SOURCE_DIR}/../main/math/rc_curves.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    ${CMAKE_SOURCE_DIR}/../main/control/mixer.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg.c
    ${CMAKE_SOURCE_DIR}/../main/osd/osd_layouts.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    # mixer.c calls logicConditionGetValue()/legacy config accessors; link them.
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_conditions.c
    ${CMAKE_SOURCE_DIR}/../main/fc/legacy_config.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_model.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_candidate.c
    ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

target_include_directories(test_control PRIVATE ${CMAKE_SOURCE_DIR}/spec/mocks/esp_idf_stub)
target_compile_definitions(test_control PRIVATE CONFIG_TARGET_FC_C6_GY87=1 TEST_MODE OUTPUT_SLOT_TEST_HOOKS)
target_link_libraries(test_control fixmath_host m)
add_test(NAME test_control COMMAND test_control)

add_executable(test_param_cache_gate
    spec/test_param_cache_gate.c
    spec/mocks/fake_rx.c
    spec/mocks/mock_pwm.c
    spec/mocks/fake_clock.c
    ${CMAKE_SOURCE_DIR}/../esp32c6/hal_pwm.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/pwm_output.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
    ${CMAKE_SOURCE_DIR}/../main/rc/rc_output.c
    ${CMAKE_SOURCE_DIR}/../main/control/servo_filter.c
    ${CMAKE_SOURCE_DIR}/../main/rc/failsafe.c
    ${CMAKE_SOURCE_DIR}/../main/fc/input_table.c
    ${CMAKE_SOURCE_DIR}/../main/control/level_trim.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid_autotune.c
    ${CMAKE_SOURCE_DIR}/../main/control/control.c
    ${CMAKE_SOURCE_DIR}/../main/fc/controlrate_profile.c
    ${CMAKE_SOURCE_DIR}/../main/fc/hil.c
    ${CMAKE_SOURCE_DIR}/../main/math/rc_curves.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    ${CMAKE_SOURCE_DIR}/../main/control/mixer.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg.c
    ${CMAKE_SOURCE_DIR}/../main/osd/osd_layouts.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/config/feature_map.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/battery.c
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_conditions.c
    ${CMAKE_SOURCE_DIR}/../main/fc/legacy_config.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_model.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_candidate.c
    ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

target_include_directories(test_param_cache_gate PRIVATE ${CMAKE_SOURCE_DIR}/spec/mocks/esp_idf_stub)
target_compile_definitions(test_param_cache_gate PRIVATE CONFIG_TARGET_FC_C6_GY87=1 TEST_MODE OUTPUT_SLOT_TEST_HOOKS)
target_link_libraries(test_param_cache_gate fixmath_host m)
add_test(NAME test_param_cache_gate COMMAND test_param_cache_gate)

add_executable(test_input_table
    spec/test_input_table.c
    spec/mocks/fake_rx.c
    spec/mocks/fake_clock.c
    spec/mocks/mock_pwm.c
    ${CMAKE_SOURCE_DIR}/../esp32c6/hal_pwm.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/pwm_output.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
    ${CMAKE_SOURCE_DIR}/../main/rc/rc_output.c
    ${CMAKE_SOURCE_DIR}/../main/control/servo_filter.c
    ${CMAKE_SOURCE_DIR}/../main/rc/failsafe.c
    ${CMAKE_SOURCE_DIR}/../main/fc/input_table.c
    ${CMAKE_SOURCE_DIR}/../main/control/level_trim.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid_autotune.c
    ${CMAKE_SOURCE_DIR}/../main/control/control.c
    ${CMAKE_SOURCE_DIR}/../main/fc/controlrate_profile.c
    ${CMAKE_SOURCE_DIR}/../main/math/rc_curves.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    ${CMAKE_SOURCE_DIR}/../main/control/mixer.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg.c
    ${CMAKE_SOURCE_DIR}/../main/osd/osd_layouts.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_conditions.c
    ${CMAKE_SOURCE_DIR}/../main/fc/legacy_config.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_model.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_candidate.c
    ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

target_include_directories(test_input_table PRIVATE ${CMAKE_SOURCE_DIR}/spec/mocks/esp_idf_stub)
target_compile_definitions(test_input_table PRIVATE CONFIG_TARGET_FC_C6_GY87=1 TEST_MODE)
target_link_libraries(test_input_table fixmath_host m)
add_test(NAME test_input_table COMMAND test_input_table)

add_executable(test_battery
    spec/test_battery.c
    spec/mocks/fake_storage.c
    spec/mocks/fake_esc_sensor.c
    spec/mocks/fake_rx.c
    spec/mocks/stub_control_limits.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/battery.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/calibration.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/mag_cal.c
    ${CMAKE_SOURCE_DIR}/../main/fc/input_table.c
    ${CMAKE_SOURCE_DIR}/../main/fc/controlrate_profile.c
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_conditions.c
    ${CMAKE_SOURCE_DIR}/../main/fc/legacy_config.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
    ${CMAKE_SOURCE_DIR}/../main/control/mixer.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    ${CMAKE_SOURCE_DIR}/../main/config/feature_map.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg.c
    ${CMAKE_SOURCE_DIR}/../main/osd/osd_layouts.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg_registry.c
    ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/../main/config/storage.c
    ${CMAKE_SOURCE_DIR}/../main/nav/mission.c
    ${CMAKE_SOURCE_DIR}/../main/led/led_config.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_fc.c
    ${CMAKE_SOURCE_DIR}/../main/fc/hil.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_sensor.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_protocol.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_model.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_candidate.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

target_include_directories(test_battery PRIVATE
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath)
target_link_libraries(test_battery fixmath_host m)
target_compile_definitions(test_battery PRIVATE CONFIG_TARGET_FC_C6_GY87=1)
add_test(NAME test_battery COMMAND test_battery)

add_executable(test_adjustments
    spec/test_adjustments.c
    spec/mocks/fake_rx.c
    spec/mocks/fake_clock.c
    spec/mocks/fake_storage.c
    spec/mocks/mock_pwm.c
    ${CMAKE_SOURCE_DIR}/../esp32c6/hal_pwm.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/pwm_output.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_adjustments.c
    ${CMAKE_SOURCE_DIR}/../main/rc/rc_output.c
    ${CMAKE_SOURCE_DIR}/../main/control/servo_filter.c
    ${CMAKE_SOURCE_DIR}/../main/rc/failsafe.c
    ${CMAKE_SOURCE_DIR}/../main/fc/input_table.c
    ${CMAKE_SOURCE_DIR}/../main/control/level_trim.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid_autotune.c
    ${CMAKE_SOURCE_DIR}/../main/control/control.c
    ${CMAKE_SOURCE_DIR}/../main/fc/controlrate_profile.c
    ${CMAKE_SOURCE_DIR}/../main/math/rc_curves.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    ${CMAKE_SOURCE_DIR}/../main/control/mixer.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg.c
    ${CMAKE_SOURCE_DIR}/../main/osd/osd_layouts.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg_registry.c
    ${CMAKE_SOURCE_DIR}/../main/config/feature_map.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/../main/config/storage.c
    ${CMAKE_SOURCE_DIR}/../main/nav/mission.c
    ${CMAKE_SOURCE_DIR}/../main/led/led_config.c
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_conditions.c
    ${CMAKE_SOURCE_DIR}/../main/fc/legacy_config.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/calibration.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/mag_cal.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_fc.c
    ${CMAKE_SOURCE_DIR}/../main/fc/hil.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_sensor.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/msp/msp_protocol.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_model.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_candidate.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

target_include_directories(test_adjustments PRIVATE
    ${CMAKE_SOURCE_DIR}/spec/mocks/esp_idf_stub
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath)
target_link_libraries(test_adjustments fixmath_host m)
target_compile_definitions(test_adjustments PRIVATE
    CONFIG_TARGET_FC_C6_GY87=1 FAKE_STORAGE_EXTERNAL_MILLIS TEST_MODE
    OUTPUT_SLOT_TEST_HOOKS)
add_test(NAME test_adjustments COMMAND test_adjustments)

add_executable(test_gnss_uart
    spec/test_gnss_uart.c
    spec/mocks/fake_uart.c
    spec/mocks/mock_serial_platform.c
    spec/mocks/mock_hal_task.c
    spec/mocks/mock_gnss_feed.c
    spec/fc_log_stub.c
    ${CMAKE_SOURCE_DIR}/../main/nav/gnss_uart.c
    ${CMAKE_SOURCE_DIR}/../main/nav/gnss_solution.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/uart/serial_port.c
    ${CMAKE_SOURCE_DIR}/../main/fc_log.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_gnss_uart PRIVATE CONFIG_TARGET_FC_C6_GY87=1)
add_test(NAME test_gnss_uart COMMAND test_gnss_uart)

add_executable(test_nmea
    spec/test_nmea.c
    spec/mocks/fake_uart.c
    spec/mocks/mock_serial_platform.c
    spec/mocks/mock_hal_task.c
    spec/fc_log_stub.c
    ${CMAKE_SOURCE_DIR}/../main/nav/gnss_uart.c
    ${CMAKE_SOURCE_DIR}/../main/nav/nmea.c
    ${CMAKE_SOURCE_DIR}/../main/nav/gnss_solution.c
    ${CMAKE_SOURCE_DIR}/../main/nav/ubx_cfg.c
    ${CMAKE_SOURCE_DIR}/../main/nav/ubx_parse.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/uart/serial_port.c
    ${CMAKE_SOURCE_DIR}/../main/fc_log.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_nmea PRIVATE CONFIG_TARGET_FC_C6_GY87=1 TEST_MODE)
add_test(NAME test_nmea COMMAND test_nmea)

add_executable(test_gnss_solution
    spec/test_gnss_solution.c
    spec/mocks/fake_clock.c
    ${CMAKE_SOURCE_DIR}/../main/nav/gnss_solution.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_gnss_solution PRIVATE CONFIG_TARGET_FC_C6_GY87=1 TEST_MODE)
add_test(NAME test_gnss_solution COMMAND test_gnss_solution)

add_executable(test_gps_fix_estimator
    spec/test_gps_fix_estimator.c
    spec/mocks/fake_clock.c
    ${CMAKE_SOURCE_DIR}/../main/nav/gps_fix_estimator.c
    ${CMAKE_SOURCE_DIR}/../main/attitude/quat.c
    ${CMAKE_SOURCE_DIR}/../main/nav/gnss_solution.c
    ${CMAKE_SOURCE_DIR}/../main/nav/position.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_gps_fix_estimator PRIVATE CONFIG_TARGET_FC_C6_GY87=1 TEST_MODE)
target_link_libraries(test_gps_fix_estimator fixmath_host m)
add_test(NAME test_gps_fix_estimator COMMAND test_gps_fix_estimator)

add_executable(test_serial_baud
    spec/test_serial_baud.c
    spec/mocks/mock_serial_platform.c
    ${CMAKE_SOURCE_DIR}/../main/uart/serial_port.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_serial_baud PRIVATE CONFIG_TARGET_FC_C6_GY87=1)
add_test(NAME test_serial_baud COMMAND test_serial_baud)

add_executable(test_position
    spec/test_position.c
    ${CMAKE_SOURCE_DIR}/spec/mocks/float_ref.c
    ${CMAKE_SOURCE_DIR}/../main/nav/position.c
    ${CMAKE_SOURCE_DIR}/../main/attitude/quat.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_position PRIVATE CONFIG_TARGET_FC_C6_GY87=1)
target_link_libraries(test_position fixmath_host m)
add_test(NAME test_position COMMAND test_position)

add_executable(test_waypoint
    spec/test_waypoint.c
    ${CMAKE_SOURCE_DIR}/../main/nav/waypoint.c
    ${CMAKE_SOURCE_DIR}/../main/nav/position.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_waypoint PRIVATE CONFIG_TARGET_FC_C6_GY87=1)
target_link_libraries(test_waypoint fixmath_host m)
add_test(NAME test_waypoint COMMAND test_waypoint)

add_executable(test_mission
    spec/test_mission.c
    ${CMAKE_SOURCE_DIR}/../main/nav/mission.c
    ${CMAKE_SOURCE_DIR}/../main/nav/waypoint.c
    ${CMAKE_SOURCE_DIR}/../main/nav/position.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_mission PRIVATE CONFIG_TARGET_FC_C6_GY87=1)
target_link_libraries(test_mission fixmath_host m)
add_test(NAME test_mission COMMAND test_mission)

add_executable(test_gps_fake
    spec/test_gps_fake.c
    spec/mocks/fake_clock.c
    ${CMAKE_SOURCE_DIR}/../main/nav/gps_fake.c
    ${CMAKE_SOURCE_DIR}/../main/nav/gnss_solution.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_gps_fake PRIVATE CONFIG_TARGET_FC_C6_GY87=1 TEST_MODE)
add_test(NAME test_gps_fake COMMAND test_gps_fake)

add_executable(test_gps_msp
    spec/test_gps_msp.c
    spec/mocks/fake_clock.c
    ${CMAKE_SOURCE_DIR}/../main/nav/gps_msp.c
    ${CMAKE_SOURCE_DIR}/../main/nav/gnss_solution.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_gps_msp PRIVATE CONFIG_TARGET_FC_C6_GY87=1 TEST_MODE)
target_link_libraries(test_gps_msp fixmath_host m)
add_test(NAME test_gps_msp COMMAND test_gps_msp)

add_executable(test_ubx_parse
    spec/test_ubx_parse.c
    spec/mocks/fake_clock.c
    ${CMAKE_SOURCE_DIR}/../main/nav/ubx_parse.c
    ${CMAKE_SOURCE_DIR}/../main/nav/gnss_solution.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_ubx_parse PRIVATE CONFIG_TARGET_FC_C6_GY87=1 TEST_MODE)
add_test(NAME test_ubx_parse COMMAND test_ubx_parse)

add_executable(test_ubx_cfg
    spec/test_ubx_cfg.c
    spec/mocks/fake_uart.c
    spec/mocks/mock_serial_platform.c
    spec/mocks/mock_hal_task.c
    spec/fc_log_stub.c
    ${CMAKE_SOURCE_DIR}/../main/nav/gnss_uart.c
    ${CMAKE_SOURCE_DIR}/../main/nav/nmea.c
    ${CMAKE_SOURCE_DIR}/../main/nav/gnss_solution.c
    ${CMAKE_SOURCE_DIR}/../main/nav/ubx_cfg.c
    ${CMAKE_SOURCE_DIR}/../main/nav/ubx_parse.c
    ${CMAKE_SOURCE_DIR}/../main/uart/serial_port.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/fc_log.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_ubx_cfg PRIVATE CONFIG_TARGET_FC_C6_GY87=1)
add_test(NAME test_ubx_cfg COMMAND test_ubx_cfg)

add_executable(test_nav
    spec/test_nav.c
    spec/mocks/fake_clock.c
    spec/mocks/param_bind_stub.c
    spec/mocks/stub_fw_nav_deps.c
    ${CMAKE_SOURCE_DIR}/../main/nav/nav.c
    ${CMAKE_SOURCE_DIR}/../main/nav/safehome.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/nav/alt_estimator.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/barometer.c
    ${CMAKE_SOURCE_DIR}/../main/nav/alt_hold.c
    ${CMAKE_SOURCE_DIR}/../main/nav/fw_altitude.c
    ${CMAKE_SOURCE_DIR}/../main/nav/fw_autoland.c
    ${CMAKE_SOURCE_DIR}/../main/nav/fw_emergency.c
    ${CMAKE_SOURCE_DIR}/../main/nav/fw_position.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    ${CMAKE_SOURCE_DIR}/../main/nav/waypoint.c
    ${CMAKE_SOURCE_DIR}/../main/nav/position.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_nav PRIVATE CONFIG_TARGET_FC_C6_GY87=1 TEST_MODE)
target_link_libraries(test_nav fixmath_host m)
add_test(NAME test_nav COMMAND test_nav)

add_executable(test_alt_hold
    spec/test_alt_hold.c
    ${CMAKE_SOURCE_DIR}/../main/nav/alt_hold.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_alt_hold PRIVATE CONFIG_TARGET_FC_C6_GY87=1)
target_link_libraries(test_alt_hold fixmath_host m)
add_test(NAME test_alt_hold COMMAND test_alt_hold)

add_executable(test_alt_estimator
    spec/test_alt_estimator.c
    ${CMAKE_SOURCE_DIR}/../main/nav/alt_estimator.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/barometer.c
    ${CMAKE_SOURCE_DIR}/../main/nav/position.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_alt_estimator PRIVATE CONFIG_TARGET_FC_C6_GY87=1)
target_link_libraries(test_alt_estimator fixmath_host m)
add_test(NAME test_alt_estimator COMMAND test_alt_estimator)

add_executable(test_barometer
    spec/test_barometer.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/barometer.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_barometer PRIVATE CONFIG_TARGET_FC_C6_GY87=1)
target_link_libraries(test_barometer m)
add_test(NAME test_barometer COMMAND test_barometer)

add_executable(test_fw_position
    spec/test_fw_position.c
    spec/mocks/param_bind_stub.c
    ${CMAKE_SOURCE_DIR}/../main/nav/fw_position.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_fw_position PRIVATE CONFIG_TARGET_FC_C6_GY87=1 TEST_MODE)
target_link_libraries(test_fw_position fixmath_host m)
add_test(NAME test_fw_position COMMAND test_fw_position)

add_executable(test_fw_throttle
    spec/test_fw_throttle.c
    spec/mocks/param_bind_stub.c
    ${CMAKE_SOURCE_DIR}/../main/nav/fw_throttle.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_fw_throttle PRIVATE CONFIG_TARGET_FC_C6_GY87=1 TEST_MODE)
target_link_libraries(test_fw_throttle fixmath_host m)
add_test(NAME test_fw_throttle COMMAND test_fw_throttle)

add_executable(test_fw_altitude
    spec/test_fw_altitude.c
    spec/mocks/param_bind_stub.c
    ${CMAKE_SOURCE_DIR}/../main/nav/fw_altitude.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_fw_altitude PRIVATE CONFIG_TARGET_FC_C6_GY87=1 TEST_MODE)
target_link_libraries(test_fw_altitude fixmath_host m)
add_test(NAME test_fw_altitude COMMAND test_fw_altitude)

add_executable(test_fw_autoland
    spec/test_fw_autoland.c
    ${CMAKE_SOURCE_DIR}/../main/nav/fw_autoland.c
    ${CMAKE_SOURCE_DIR}/../main/nav/waypoint.c
    ${CMAKE_SOURCE_DIR}/../main/nav/position.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_fw_autoland PRIVATE CONFIG_TARGET_FC_C6_GY87=1 TEST_MODE)
target_link_libraries(test_fw_autoland fixmath_host m)
add_test(NAME test_fw_autoland COMMAND test_fw_autoland)

add_executable(test_fw_emergency
    spec/test_fw_emergency.c
    ${CMAKE_SOURCE_DIR}/../main/nav/fw_emergency.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_fw_emergency PRIVATE CONFIG_TARGET_FC_C6_GY87=1 TEST_MODE)
target_link_libraries(test_fw_emergency -lm)
add_test(NAME test_fw_emergency COMMAND test_fw_emergency)

add_executable(test_fw_launch
    spec/test_fw_launch.c
    ${CMAKE_SOURCE_DIR}/../main/nav/fw_launch.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_fw_launch PRIVATE CONFIG_TARGET_FC_C6_GY87=1 TEST_MODE)
target_link_libraries(test_fw_launch fixmath_host m)
add_test(NAME test_fw_launch COMMAND test_fw_launch)

add_executable(test_pid_autotune
    spec/test_pid_autotune.c
    spec/mocks/param_bind_stub.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid_autotune.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_pid_autotune PRIVATE CONFIG_TARGET_FC_C6_GY87=1 TEST_MODE)
target_link_libraries(test_pid_autotune fixmath_host m)
add_test(NAME test_pid_autotune COMMAND test_pid_autotune)

add_executable(test_osd
    spec/test_osd.c
    ${CMAKE_SOURCE_DIR}/../main/osd/osd.c
    ${CMAKE_SOURCE_DIR}/../main/osd/osd_layouts.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_osd PRIVATE CONFIG_TARGET_FC_C6_GY87=1 TEST_MODE)
target_link_libraries(test_osd m)
add_test(NAME test_osd COMMAND test_osd)

add_executable(test_wind_estimator
    spec/test_wind_estimator.c
    ${CMAKE_SOURCE_DIR}/../main/nav/wind_estimator.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_wind_estimator PRIVATE CONFIG_TARGET_FC_C6_GY87=1 TEST_MODE)
target_link_libraries(test_wind_estimator fixmath_host m)
add_test(NAME test_wind_estimator COMMAND test_wind_estimator)

add_executable(test_level_trim
    spec/test_level_trim.c
    ${CMAKE_SOURCE_DIR}/../main/control/level_trim.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/math/rc_curves.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_level_trim PRIVATE CONFIG_TARGET_FC_C6_GY87=1 TEST_MODE)
target_link_libraries(test_level_trim fixmath_host m)
add_test(NAME test_level_trim COMMAND test_level_trim)

add_executable(test_sil_plant
    spec/test_sil_plant.c
    ${CMAKE_SOURCE_DIR}/sil/sil_plant.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_include_directories(test_sil_plant PRIVATE ${CMAKE_SOURCE_DIR}/sil)
target_link_libraries(test_sil_plant m)
target_compile_options(test_sil_plant PRIVATE -Wall -Wextra -Werror)
add_test(NAME test_sil_plant COMMAND test_sil_plant)

add_executable(test_float_ref
    spec/test_float_ref.c
    spec/mocks/float_ref.c
    ${CMAKE_SOURCE_DIR}/sil/attitude_ref.c
    ${CMAKE_SOURCE_DIR}/../main/attitude/mahony.c
    ${CMAKE_SOURCE_DIR}/../main/attitude/quat.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/../main/math/attitude_math.c
    ${CMAKE_SOURCE_DIR}/../main/nav/position.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_include_directories(test_float_ref PRIVATE ${CMAKE_SOURCE_DIR}/sil)
target_compile_definitions(test_float_ref PRIVATE CONFIG_TARGET_FC_C6_GY87=1 UNITY_INCLUDE_DOUBLE)
target_link_libraries(test_float_ref fixmath_host m)
add_test(NAME test_float_ref COMMAND test_float_ref)

# T3 SIL harness: separate targets, intentionally not registered with ctest.
set(SIL_DIR ${CMAKE_SOURCE_DIR}/sil)
set(SIL_SCENARIO_DIR "${SIL_DIR}/scenarios")
set(SIL_REPORT_DIR "${SIL_DIR}/reports")

add_library(sil_core STATIC
    ${SIL_DIR}/sil.c
    ${SIL_DIR}/sil_input.c
    ${SIL_DIR}/sil_platform.c
    ${SIL_DIR}/sil_stubs.c
    ${SIL_DIR}/sil_scenarios.c
    ${SIL_DIR}/sil_plant.c
    ${CMAKE_SOURCE_DIR}/../main/fc_main.c
    ${CMAKE_SOURCE_DIR}/../main/rc/stick_commands.c
    ${CMAKE_SOURCE_DIR}/../main/fc_log.c
    ${CMAKE_SOURCE_DIR}/../main/sched/scheduler.c
    ${CMAKE_SOURCE_DIR}/../main/config/feature_map.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/sensor_bus.c
    ${CMAKE_SOURCE_DIR}/../main/fc/hil.c
    ${SENSOR_DRIVER_SOURCES}
    ${CMAKE_SOURCE_DIR}/../main/sensors/battery.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/rangefinder.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/rangefinder_virtual.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/rangefinder_msp.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/rangefinder_fake.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/diagnostics.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/esc_sensor.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/ibus/ibus_esc.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/ibus/ibus_master_service.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/ibus/ibus_master.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/ibus/ibus_slave.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/ibus/ibus_telemetry_port.c
    ${CMAKE_SOURCE_DIR}/../main/bridge/ibus_telemetry.c
    ${CMAKE_SOURCE_DIR}/../main/uart/serial_port.c
    ${CMAKE_SOURCE_DIR}/spec/mocks/mock_serial_platform.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/calibration.c
    ${CMAKE_SOURCE_DIR}/../main/sensors/mag_cal.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/../main/math/attitude_math.c
    ${CMAKE_SOURCE_DIR}/../main/attitude/attitude.c
    ${CMAKE_SOURCE_DIR}/../main/attitude/gyro_analysis.c
    ${CMAKE_SOURCE_DIR}/../main/attitude/mahony.c
    ${CMAKE_SOURCE_DIR}/../main/attitude/quat.c
    ${CMAKE_SOURCE_DIR}/../main/math/fft_q15.c
    ${CMAKE_SOURCE_DIR}/../main/control/level_trim.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid_autotune.c
    ${CMAKE_SOURCE_DIR}/../main/control/control.c
    ${CMAKE_SOURCE_DIR}/../main/fc/controlrate_profile.c
    ${CMAKE_SOURCE_DIR}/../main/math/rc_curves.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    ${CMAKE_SOURCE_DIR}/../main/control/mixer.c
    ${CMAKE_SOURCE_DIR}/../main/control/servo_autotrim.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_adjustments.c
    ${CMAKE_SOURCE_DIR}/../main/fc/input_table.c
    ${CMAKE_SOURCE_DIR}/../main/rc/rc_output.c
    ${CMAKE_SOURCE_DIR}/../main/control/servo_filter.c
    ${CMAKE_SOURCE_DIR}/../main/rc/failsafe.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/sbus/sbus_output.c
    ${CMAKE_SOURCE_DIR}/../main/nav/nav.c
    ${CMAKE_SOURCE_DIR}/../main/nav/waypoint.c
    ${CMAKE_SOURCE_DIR}/../main/nav/position.c
    ${CMAKE_SOURCE_DIR}/../main/nav/gps_fix_estimator.c
    ${CMAKE_SOURCE_DIR}/../main/nav/nmea.c
    ${CMAKE_SOURCE_DIR}/../main/nav/gnss_solution.c
    ${CMAKE_SOURCE_DIR}/../main/nav/gnss_uart.c
    ${CMAKE_SOURCE_DIR}/../main/nav/ubx_cfg.c
    ${CMAKE_SOURCE_DIR}/../main/nav/ubx_parse.c
    ${CMAKE_SOURCE_DIR}/../main/nav/alt_estimator.c
    ${CMAKE_SOURCE_DIR}/../main/nav/alt_hold.c
    ${CMAKE_SOURCE_DIR}/../main/nav/fw_altitude.c
    ${CMAKE_SOURCE_DIR}/../main/nav/fw_autoland.c
    ${CMAKE_SOURCE_DIR}/../main/nav/fw_emergency.c
    ${CMAKE_SOURCE_DIR}/../main/nav/fw_launch.c
    ${CMAKE_SOURCE_DIR}/../main/nav/fw_position.c
    ${CMAKE_SOURCE_DIR}/../main/nav/fw_throttle.c
    ${CMAKE_SOURCE_DIR}/../main/nav/wind_estimator.c
    ${CMAKE_SOURCE_DIR}/../main/nav/safehome.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/config/storage.c
    ${CMAKE_SOURCE_DIR}/../main/nav/mission.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg.c
    ${CMAKE_SOURCE_DIR}/../main/osd/osd_layouts.c
    ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
    ${CMAKE_SOURCE_DIR}/../main/led/led_config.c
    ${CMAKE_SOURCE_DIR}/../main/led/led_effect.c
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_conditions.c
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_condition_engine.c
    ${CMAKE_SOURCE_DIR}/../main/fc/legacy_config.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/pwm_output.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_model.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_candidate.c
    ${CMAKE_SOURCE_DIR}/../esp32c6/hal_pwm.c
    ${CMAKE_SOURCE_DIR}/../main/led/status_led.c
    ${CMAKE_SOURCE_DIR}/../main/beep/feature_config.c
    ${CMAKE_SOURCE_DIR}/spec/mocks/mock_pwm.c
    ${CMAKE_SOURCE_DIR}/spec/mocks/mock_ws2812.c
    ${CMAKE_SOURCE_DIR}/spec/mocks/mock_gpio_led.c
    ${CMAKE_SOURCE_DIR}/spec/mocks/mock_i2c.c
    ${CMAKE_SOURCE_DIR}/spec/mocks/fake_storage.c
    ${CMAKE_SOURCE_DIR}/spec/mocks/mock_hal_task.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

target_include_directories(sil_core PRIVATE
    ${SIL_DIR}
    ${CMAKE_SOURCE_DIR}/spec/mocks/esp_idf_stub
)
target_compile_definitions(sil_core PRIVATE
    CONFIG_TARGET_FC_C6_GY87=1
    SIL_HOST
    FAKE_STORAGE_EXTERNAL_MILLIS
    "SIL_SCENARIO_DIR=\"${SIL_SCENARIO_DIR}\""
    "SIL_REPORT_DIR=\"${SIL_REPORT_DIR}\""
)
target_link_libraries(sil_core PUBLIC fixmath_host m)

add_executable(sil_runner ${SIL_DIR}/sil_runner.c)
target_include_directories(sil_runner PRIVATE ${SIL_DIR})
target_compile_definitions(sil_runner PRIVATE CONFIG_TARGET_FC_C6_GY87=1)
target_link_libraries(sil_runner PRIVATE -Wl,--whole-archive sil_core -Wl,--no-whole-archive)

add_executable(sil_self_test
    ${SIL_DIR}/sil_self_test.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_include_directories(sil_self_test PRIVATE
    ${SIL_DIR}
    ${CMAKE_SOURCE_DIR}/vendor/unity/src
)
target_compile_definitions(sil_self_test PRIVATE
    "SIL_SCENARIO_DIR=\"${SIL_SCENARIO_DIR}\""
)
target_link_libraries(sil_self_test PRIVATE -Wl,--whole-archive sil_core -Wl,--no-whole-archive)

add_custom_target(sil_check
    COMMAND ${CMAKE_COMMAND} -E echo "Run tools/sil_run.sh to execute the SIL scenarios"
)

add_executable(test_pg
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath/fix16.c
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath/fix16_sqrt.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    spec/test_pg.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg.c
    ${CMAKE_SOURCE_DIR}/../main/osd/osd_layouts.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg_registry.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/fc/legacy_config.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
)
target_compile_definitions(test_pg PRIVATE CONFIG_TARGET_FC_C6_GY87=1)
add_test(NAME test_pg COMMAND test_pg)

add_executable(test_safehome
    spec/test_safehome.c
    spec/mocks/fake_clock.c
    ${CMAKE_SOURCE_DIR}/../main/nav/safehome.c
    ${CMAKE_SOURCE_DIR}/../main/nav/position.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/config/feature_map.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    spec/fc_log_stub.c
    ${CMAKE_SOURCE_DIR}/../main/fc_log.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_safehome PRIVATE CONFIG_TARGET_FC_C6_GY87=1 TEST_MODE)
target_link_libraries(test_safehome fixmath_host m)
add_test(NAME test_safehome COMMAND test_safehome)

add_executable(test_rate_dynamics
    spec/test_rate_dynamics.c
    ${CMAKE_SOURCE_DIR}/../main/control/rate_dynamics.c
    ${CMAKE_SOURCE_DIR}/../main/config/feature_map.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    spec/fc_log_stub.c
    ${CMAKE_SOURCE_DIR}/../main/fc_log.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_rate_dynamics PRIVATE CONFIG_TARGET_FC_C6_GY87=1)
target_link_libraries(test_rate_dynamics fixmath_host m)
add_test(NAME test_rate_dynamics COMMAND test_rate_dynamics)

add_executable(test_storage_v17
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath/fix16.c
    ${CMAKE_SOURCE_DIR}/../third_party/libfixmath/fix16_sqrt.c
    ${CMAKE_SOURCE_DIR}/../main/math/fixed.c
    ${CMAKE_SOURCE_DIR}/../main/control/pid.c
    spec/test_storage_v17.c
    spec/mocks/fake_storage.c
    ${CMAKE_SOURCE_DIR}/../main/config/storage.c
    ${CMAKE_SOURCE_DIR}/../main/nav/mission.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg.c
    ${CMAKE_SOURCE_DIR}/../main/osd/osd_layouts.c
    ${CMAKE_SOURCE_DIR}/../main/config/pg_registry.c
    ${CMAKE_SOURCE_DIR}/../main/config/param.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_defaults.c
    ${CMAKE_SOURCE_DIR}/../main/config/param_inav_index.c
    ${CMAKE_SOURCE_DIR}/../main/config/port_config.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_slot.c
    ${CMAKE_SOURCE_DIR}/../main/led/led_config.c
    ${CMAKE_SOURCE_DIR}/../main/fc/logic_conditions.c
    ${CMAKE_SOURCE_DIR}/../main/fc/legacy_config.c
    ${CMAKE_SOURCE_DIR}/../main/fc/rc_modes.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
    ${CMAKE_SOURCE_DIR}/../main/fc/runtime_config.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_model.c
    ${CMAKE_SOURCE_DIR}/../main/pwm/output_candidate.c
    ${CMAKE_SOURCE_DIR}/../main/control/mixer.c
    ${CMAKE_SOURCE_DIR}/../main/config/feature_map.c
    ${CMAKE_SOURCE_DIR}/../main/fc/input_table.c
    ${CMAKE_SOURCE_DIR}/../main/fc/controlrate_profile.c
    ${CMAKE_SOURCE_DIR}/spec/mocks/stub_control_limits.c
        ${CMAKE_SOURCE_DIR}/../main/config/output_config_guard.c
    )

target_compile_definitions(test_storage_v17 PRIVATE CONFIG_TARGET_FC_C6_GY87=1)
add_test(NAME test_storage_v17 COMMAND test_storage_v17)

add_executable(test_hil
    spec/test_hil.c
    ${CMAKE_SOURCE_DIR}/../main/fc/hil.c
    spec/mocks/fake_clock.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_hil PRIVATE TEST_MODE CONFIG_TARGET_FC_C6_GY87=1)
target_link_libraries(test_hil m)
target_compile_options(test_hil PRIVATE -Wall -Wextra -Werror)
add_test(NAME test_hil COMMAND test_hil)

add_executable(test_stick_commands
    spec/test_stick_commands.c
    ${CMAKE_SOURCE_DIR}/../main/rc/stick_commands.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_stick_commands PRIVATE TEST_MODE CONFIG_TARGET_FC_C6_GY87=1)
target_compile_options(test_stick_commands PRIVATE -Wall -Wextra -Werror)
add_test(NAME test_stick_commands COMMAND test_stick_commands)

add_executable(test_ibus_telemetry
    spec/test_ibus_telemetry.c
    ${CMAKE_SOURCE_DIR}/../main/bridge/ibus_telemetry.c
    ${CMAKE_SOURCE_DIR}/../main/protocol/ibus/ibus_slave.c
    ${CMAKE_SOURCE_DIR}/vendor/unity/src/unity.c
)
target_compile_definitions(test_ibus_telemetry PRIVATE TEST_MODE USE_SPD_RPM CONFIG_TARGET_FC_C6_GY87=1)
target_compile_options(test_ibus_telemetry PRIVATE -Wall -Wextra -Werror)
target_link_libraries(test_ibus_telemetry m)
add_test(NAME test_ibus_telemetry COMMAND test_ibus_telemetry)

set(LEGACY_C6_HOST_TARGETS
    msp_protocol_v2_tests
    sbus_parser_tests
    test_units
    test_fixed_primitives
    test_fixed_transcendental
    test_fixed_composition
    test_attitude_math
    test_fft_q15
    test_gyro_analysis
    test_fc_log
    test_output_candidate
    test_serial_port
    test_ble_window
    test_serial_ble
    test_lp_ring
    test_param_inav_index
    test_status_led
    test_quat
    test_mahony
    test_pid
    test_servo_filter
    test_ibus_master_service
    test_fc_bridge
    test_crsf_telem
    test_sil_plant
    sil_self_test
)
foreach(legacy_target IN LISTS LEGACY_C6_HOST_TARGETS)
    target_compile_definitions(${legacy_target} PRIVATE CONFIG_TARGET_FC_C6_GY87=1)
endforeach()
