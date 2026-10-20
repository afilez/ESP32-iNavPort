# Toolchain file for STM32F401 bare-metal build (arm-none-eabi-gcc)
# Skips CMake's compiler test because bare-metal newlib needs nosys specs.

set(CMAKE_C_COMPILER arm-none-eabi-gcc)
set(CMAKE_C_COMPILER_WORKS 1)
set(CMAKE_CXX_COMPILER arm-none-eabi-g++)
set(CMAKE_CXX_COMPILER_WORKS 1)
set(CMAKE_ASM_COMPILER arm-none-eabi-as)

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR cortex-m4)

set(CMAKE_C_FLAGS "-O2 -g0 -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16 -ffunction-sections -fdata-sections -std=gnu11" CACHE STRING "" FORCE)
set(CMAKE_ASM_FLAGS "-mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16" CACHE STRING "" FORCE)

# Disable ASM compile definitions — ARM assembler doesn't understand CMake's --defspec format
set(CMAKE_ASM_DEFINES_FLAG "")
set(CMAKE_ASM_INCLUDE_FLAG "")
