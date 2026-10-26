idf_component_register(
    SRCS
        "f1_bench.c"
        "../../../main/math/fixed.c"
        "../../../main/fc_log.c"
        "../../../esp32c6/fc_log_port.c"
        "../../../third_party/libfixmath/fix16.c"
        "../../../third_party/libfixmath/fix16_sqrt.c"
    INCLUDE_DIRS
        "../../../main"
        "../../../main/math"
        "../../../third_party/libfixmath"
)
target_compile_definitions(${COMPONENT_LIB} PRIVATE FIXMATH_NO_CACHE)
