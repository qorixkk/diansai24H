# ARM Cortex-M 交叉编译工具链
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR cortex-m0plus)

find_program(CMAKE_C_COMPILER NAMES arm-none-eabi-gcc
    HINTS ENV ARM_GCC_ROOT
    PATHS "C:/ti/gcc_arm_none_eabi_9_2_1"
    PATH_SUFFIXES bin
    REQUIRED)
set(CMAKE_ASM_COMPILER "${CMAKE_C_COMPILER}")

# 使用同一套工具链生成 HEX、BIN 并统计固件大小。
get_filename_component(ARM_BIN "${CMAKE_C_COMPILER}" DIRECTORY)
find_program(CMAKE_OBJCOPY arm-none-eabi-objcopy PATHS "${ARM_BIN}" NO_DEFAULT_PATH REQUIRED)
find_program(CMAKE_SIZE arm-none-eabi-size PATHS "${ARM_BIN}" NO_DEFAULT_PATH REQUIRED)

# 汇编语言也要带上目标架构，否则 .s/.S 会按宿主默认架构汇编
set(CMAKE_ASM_FLAGS "-mcpu=cortex-m0plus -mthumb")

set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
