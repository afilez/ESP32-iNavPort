# Build the link-guard probe and succeed only when the link fails on
# rxGetChannelValue and does not fail on mspLegacyConfig.  No WILL_FAIL: the
# probe is expected to be unlinkable, and success means the expected gap.

if(NOT DEFINED PROBE)
    message(FATAL_ERROR "run_link_guard.cmake needs -DPROBE=<target>")
endif()

execute_process(
    COMMAND ${CMAKE_COMMAND} --build ${CMAKE_BINARY_DIR} --target ${PROBE}
    RESULT_VARIABLE build_result
    OUTPUT_VARIABLE build_out
    ERROR_VARIABLE build_err
)

set(link_output "${build_out}\n${build_err}")

if(NOT link_output MATCHES "undefined reference to .rxGetChannelValue.")
    message(FATAL_ERROR
        "link guard: expected 'undefined reference to `rxGetChannelValue`'\n"
        "build result: ${build_result}\n${link_output}")
endif()

if(link_output MATCHES "undefined reference to .mspLegacyConfig")
    message(FATAL_ERROR
        "link guard: mspLegacyConfig must be defined by the probe sources\n"
        "${link_output}")
endif()

message(STATUS "link guard: rxGetChannelValue is undefined as expected")
