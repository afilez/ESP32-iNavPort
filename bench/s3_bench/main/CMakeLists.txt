idf_component_register(
    SRCS
        "s3_bench.c"
        "../../../main/math/fixed.c"
        "../../../main/math/fft_q15.c"
        "../../../third_party/libfixmath/fix16.c"
        "../../../third_party/libfixmath/fix16_sqrt.c"
    INCLUDE_DIRS
        "../../../main"
        "../../../main/math"
        "../../../third_party/libfixmath"
)
target_compile_definitions(${COMPONENT_LIB} PRIVATE FIXMATH_NO_CACHE)
