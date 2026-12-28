cmake_minimum_required(VERSION 3.16)

# Use CMAKE_SOURCE_DIR to locate platform-specific sources at project root level
if(CONFIG_TARGET_FC_C6_GY87 OR CONFIG_TARGET_FC_C6_NOGYRO)
    file(GLOB_RECURSE PLATFORM_SOURCES "${CMAKE_SOURCE_DIR}/esp32c6/*.c")
    list(FILTER PLATFORM_SOURCES EXCLUDE REGEX "/lp_core/")
    set(PLATFORM_INCLUDE_DIRS "${CMAKE_SOURCE_DIR}/esp32c6")
elseif(CONFIG_TARGET_FC_S3_GY87)
    file(GLOB_RECURSE PLATFORM_SOURCES "${CMAKE_SOURCE_DIR}/esp32s3/*.c")
    list(FILTER PLATFORM_SOURCES EXCLUDE REGEX "/lp_core/")
    set(PLATFORM_INCLUDE_DIRS "${CMAKE_SOURCE_DIR}/esp32s3")
elseif(NOT DEFINED CONFIG_IDF_TARGET)
    # Component-requirements pass: sdkconfig is not loaded yet, so no TARGET
    # can be resolved and no sources are compiled in this pass.
else()
    message(FATAL_ERROR "No TARGET selected: choose CONFIG_TARGET_FC_C6_GY87, CONFIG_TARGET_FC_S3_GY87 or CONFIG_TARGET_FC_C6_NOGYRO in the TARGET_INSTANCE Kconfig choice")
endif()

# FC_C6_GY87 binds the LP UART, so it needs the LP UART driver as soon as UART
# is initialised.
if(NOT (CONFIG_ULP_COPROC_ENABLED AND CONFIG_ULP_COPROC_TYPE_LP_CORE))
    list(FILTER PLATFORM_SOURCES EXCLUDE REGEX "/hal_lp_uart\\.c$")
endif()

# The S3 target replaces the shared single-table scheduler with the dual-core
# implementation in esp32s3/sched_dual.c, which the platform glob above picks
# up. Every other build keeps sched/scheduler.c.
if(CONFIG_TARGET_FC_S3_GY87)
    set(SCHEDULER_SOURCES "")
else()
    set(SCHEDULER_SOURCES "sched/scheduler.c")
endif()

idf_component_register(
    SRCS
        "main.c"
        "fc_main.c"
        "uart/uart_manager.c"
        "uart/serial_port.c"
        "ble/ble_window.c"
        "math/fixed.c"
        "math/fft_q15.c"
        "math/attitude_math.c"
        "math/rc_curves.c"
        "attitude/quat.c"
        "attitude/mahony.c"
        "attitude/attitude.c"
        "attitude/gyro_analysis.c"
        "control/pid.c"
        "control/mixer.c"
        "control/servo_filter.c"
        "control/servo_autotrim.c"
        "control/level_trim.c"
        "control/pid_autotune.c"
        "control/control.c"
        "control/rate_dynamics.c"
        ${SCHEDULER_SOURCES}
        "fc_log.c"
        "fc/hil.c"
        "fc/logic_conditions.c"
        "fc/logic_condition_engine.c"
        "fc/controlrate_profile.c"
        "fc/input_table.c"
        "fc/legacy_config.c"
        "fc/rc_adjustments.c"
        "fc/rc_modes.c"
        "fc/runtime_config.c"
        "config/feature_map.c"
        "config/output_config_guard.c"
        "config/param.c"
        "config/param_defaults.c"
        "config/param_inav_index.c"
        "config/pg.c"
        "config/pg_registry.c"
        "config/port_config.c"
        "config/pin_plan.c"
        "config/storage.c"
        "sensors/mpu6050.c"
        "sensors/bmp180.c"
        "sensors/driver_registry.c"
        "sensors/accgyro_mpu_common.c"
        "sensors/accgyro_mpu6050.c"
        "sensors/accgyro_mpu6500.c"
        "sensors/accgyro_mpu9250.c"
        "sensors/accgyro_icm20602.c"
        "sensors/compass_qmc5883l.c"
        "sensors/compass_qmc5883p.c"
        "sensors/compass_hmc5883l.c"
        "sensors/compass_ak8963.c"
        "sensors/baro_bmp180.c"
        "sensors/baro_bmp280.c"
        "sensors/barometer.c"
        "sensors/rangefinder.c"
        "sensors/rangefinder_virtual.c"
        "sensors/rangefinder_msp.c"
        "sensors/rangefinder_fake.c"
        "sensors/diagnostics.c"
        "sensors/mag.c"
        "sensors/mag_cal.c"
        "sensors/calibration.c"
        "sensors/sensor_bus.c"
        "sensors/battery.c"
        "sensors/adc.c"
        "sensors/esc_sensor.c"
        "nav/gnss_uart.c"
        "nav/nmea.c"
        "nav/gnss_solution.c"
        "nav/gps_msp.c"
        "nav/gps_fake.c"
        "nav/ubx_parse.c"
        "nav/position.c"
        "nav/gps_fix_estimator.c"
        "nav/waypoint.c"
        "nav/mission.c"
        "nav/nav.c"
        "nav/safehome.c"
        "nav/alt_estimator.c"
        "nav/alt_hold.c"
        "nav/fw_altitude.c"
        "nav/fw_autoland.c"
        "nav/fw_emergency.c"
        "nav/fw_launch.c"
        "nav/fw_position.c"
        "nav/fw_throttle.c"
        "nav/wind_estimator.c"
        "nav/ubx_cfg.c"
        "../third_party/libfixmath/fix16.c"
        "../third_party/libfixmath/fix16_sqrt.c"
        "bridge/msp_to_crsf.c"
        "bridge/msp_to_crsf_compat.c"
        "bridge/crsf_bridge.c"
        "telemetry/crsf_telem.c"
        "telemetry/jeti_telem.c"
        "bridge/fc_bridge.c"
        "cli/console.c"
        "protocol/msp/msp_protocol.c"
        "protocol/msp/msp_serial.c"
        "protocol/msp/msp_fc.c"
        "osd/osd.c"
        "osd/osd_layouts.c"
        "protocol/msp/msp_sensor.c"
        "protocol/crsf/crsf_protocol.c"
        "protocol/ibus/ibus_protocol.c"
        "protocol/ibus/ibus_master.c"
        "protocol/ibus/ibus_slave.c"
        "protocol/ibus/ibus_telemetry_port.c"
        "protocol/ibus/ibus_esc.c"
        "protocol/ibus/ibus_master_service.c"
        "protocol/jeti/jeti_exbus_protocol.c"
        "protocol/sbus/sbus.c"
        "protocol/sbus/sbus_output.c"
        "bridge/ibus_telemetry.c"
        "pwm/output_slot.c"
        "pwm/output_candidate.c"
        "pwm/output_model.c"
        "pwm/pwm_output.c"
        "rc/rc_output.c"
        "rc/failsafe.c"
        "rc/stick_commands.c"
        "rx/rx.c"
        "rx/rx_crsf.c"
        "rx/rx_ibus.c"
        "rx/rx_sbus.c"
        "rx/rx_jetiexbus.c"
        "led/status_led.c"
        "led/led_strip.c"
        "led/led_config.c"
        "led/led_effect.c"
        "beep/feature_config.c"
        ${PLATFORM_SOURCES}
    INCLUDE_DIRS "." "math" "../hw" "${PLATFORM_INCLUDE_DIRS}"
    REQUIRES driver ulp esp_adc esp_driver_ledc esp_driver_mcpwm esp_timer esp_driver_i2c esp_driver_usb_serial_jtag esp_driver_rmt nvs_flash bt
)

if(CONFIG_ULP_COPROC_ENABLED AND CONFIG_ULP_COPROC_TYPE_LP_CORE)
    set(ulp_app_name lp_uart)
    set(ulp_lp_core_sources "../esp32c6/lp_core/lp_uart.c")
    set(ulp_exp_dep_srcs "../esp32c6/hal_lp_uart.c")
    ulp_embed_binary(${ulp_app_name} "${ulp_lp_core_sources}" "${ulp_exp_dep_srcs}")
endif()

if(CONFIG_TARGET_FC_C6_GY87 OR CONFIG_TARGET_FC_S3_GY87 OR CONFIG_TARGET_FC_C6_NOGYRO)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE USE_AUTOTUNE_FIXED_WING=1)
endif()

# The rate-dynamics filter is reached only through a weak extern: link-guard
# host fixtures omit that object, so every reference site must tolerate a NULL.
# A weak reference does not pull an archive member, so without this anchor the
# firmware would link and run with the filter silently absent.  Force the
# member into the image; the weak reference then resolves to the real
# implementation.
target_link_options(${COMPONENT_LIB} INTERFACE
    "-Wl,-u,rateDynamicsApply"
    "-Wl,-u,adcInit"
    "-Wl,-u,adcGetChannel"
    "-Wl,-u,adcGetMillivolts"
)

target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Werror=all -Wno-error=unused-function -Wno-error=unused-const-variable)

target_include_directories(${COMPONENT_LIB} PRIVATE "${CMAKE_SOURCE_DIR}/third_party/libfixmath")
set_source_files_properties(
    "${CMAKE_SOURCE_DIR}/third_party/libfixmath/fix16.c"
    "${CMAKE_SOURCE_DIR}/third_party/libfixmath/fix16_sqrt.c"
    PROPERTIES COMPILE_DEFINITIONS "FIXMATH_NO_CACHE"
               COMPILE_OPTIONS "-Wno-error")
