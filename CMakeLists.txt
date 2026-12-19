cmake_minimum_required(VERSION 3.16)

# 指定编译平台/架构与语言标准, 推荐指定Ninja为构建工具,可以加快编译速度(相比make)
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

# 指定工具链
set(CMAKE_C_COMPILER_FORCED TRUE) # skip compiler test
set(CMAKE_CXX_COMPILER_FORCED TRUE)
set(CMAKE_C_COMPILER arm-none-eabi-gcc)
set(CMAKE_ASM_COMPILER arm-none-eabi-gcc)
set(CMAKE_OBJCOPY arm-none-eabi-objcopy)
set(CMAKE_OBJDUMP arm-none-eabi-objdump)
set(SIZE arm-none-eabi-size)
set(CMAKE_AR arm-none-eabi-ar)
set(CMAKE_C_STANDARD 17)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# 指定工程名称和语言类型
project(basic_framework C ASM)

# 默认工程沿用 robot_def.h 和 Ozone 的 basic_framework.elf。
set(DART_CONTROL_MODE "" CACHE STRING "Empty uses robot_def.h, 0 manual, 1 remote auto, 2 Bluetooth auto")
set(DART_PID_CAPTURE_ENABLE "" CACHE STRING "Empty uses robot_def.h, 0 normal, 1 PID capture")
set(FIRMWARE_NAME ${PROJECT_NAME})
if(NOT "${DART_CONTROL_MODE}" STREQUAL "")
    if(NOT "${DART_CONTROL_MODE}" MATCHES "^[012]$")
        message(FATAL_ERROR "DART_CONTROL_MODE must be 0, 1 or 2")
    endif()
    set(MODE_NAMES manual remote_auto bluetooth_auto)
    list(GET MODE_NAMES ${DART_CONTROL_MODE} MODE_NAME)
    set(FIRMWARE_NAME dart_${MODE_NAME})
    add_compile_definitions(DART_CONTROL_MODE=${DART_CONTROL_MODE})
endif()
if(NOT "${DART_PID_CAPTURE_ENABLE}" STREQUAL "")
    if(NOT "${DART_PID_CAPTURE_ENABLE}" MATCHES "^[01]$")
        message(FATAL_ERROR "DART_PID_CAPTURE_ENABLE must be 0 or 1")
    endif()
    add_compile_definitions(DART_PID_CAPTURE_ENABLE=${DART_PID_CAPTURE_ENABLE})
endif()

# 选择构建类型
set(CMAKE_BUILD_TYPE Debug) # Debug Release RelWithDebInfo MinSizeRel

# board specific settings, arch/fpu/instruction
set(MCU_FLAGS -mcpu=cortex-m4 -mthumb -mthumb-interwork -mfloat-abi=hard -mfpu=fpv4-sp-d16)
set(LINKER_SCRIPT "${CMAKE_SOURCE_DIR}/STM32F407IGHx_FLASH.ld") # 指定链接脚本
set(AHRS_LIB "${CMAKE_SOURCE_DIR}/modules/algorithm/AHRS.lib")
link_directories(${CMAKE_SOURCE_DIR}/Middlewares/ST/ARM/DSP/Lib)

# Generic compiler settings for optimization and basic link lib
add_compile_options(-pipe ${MCU_FLAGS} -Wall -Werror -fmessage-length=0 # basic options
    -ffunction-sections -fdata-sections -fno-common # optimize options
)
add_link_options(-pipe ${MCU_FLAGS} -T${LINKER_SCRIPT}
    -Wl,--gc-sections -flto -specs=nano.specs -specs=nosys.specs # optimize options
    -Wl,-Map=${PROJECT_BINARY_DIR}/${FIRMWARE_NAME}.map -Wl,--cref -Wl,--print-memory-usage # map options
) # if your executable is too large , try option '-s' to strip symbols

# add_compile_definitions() works for compile stage
# while add_definitions() works for both compile and link stage
add_definitions(
    -DUSE_CMAKE_BUILD # 区分EIDE与Cmake构建，两种方式互不兼容
    -DUSE_HAL_DRIVER
    -DSTM32F407xx
    -DARM_MATH_CM4
) # need -D<macro> to define macro

# add inc
# 递归包含头文件的函数
function(include_sub_directories_recursively root_dir)
    if(IS_DIRECTORY ${root_dir}) # 当前路径是一个目录吗，是的话就加入到包含目录
        message("include dir: " ${root_dir})
        include_directories(${root_dir})
    endif()

    file(GLOB ALL_SUB RELATIVE ${root_dir} ${root_dir}/*) # 获得当前目录下的所有文件，让如ALL_SUB列表中

    foreach(sub ${ALL_SUB})
        if(IS_DIRECTORY ${root_dir}/${sub})
            include_sub_directories_recursively(${root_dir}/${sub}) # 对子目录递归调用，包含
        endif()
    endforeach()
endfunction()

include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/Drivers)
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/Middlewares)
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/bsp)
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/modules)
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/application)
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/Inc)

# add source, only surfix .c
file(GLOB_RECURSE SOURCES CONFIGURE_DEPENDS
    "Drivers/*.c"
    "Src/*.c"
    "Middlewares/*.c"
    "bsp/*.c"
    "modules/*.c"
    "application/*.c"
)

# 当前固件只启用飞镖发射应用；云台和装弹目录仅作为后续功能预留，不参与本次构建。
list(FILTER SOURCES EXCLUDE REGEX "(^|.*/)application/gimbal/.*\\.c$")
list(FILTER SOURCES EXCLUDE REGEX "(^|.*/)application/load/.*\\.c$")

# 当前飞镖应用未接入这些旧模块；裁判系统还依赖已移除的 robot_cmd/robot_test。
list(FILTER SOURCES EXCLUDE REGEX "(^|.*/)modules/(master_machine|referee|watttmeter)/.*\\.c$")

# 汇编文件路径
# ENABLE_LANGUAGE(ASM)
set(ASM_SOURCES
    startup_stm32f407xx.s
    Middlewares/Third_Party/SEGGER/RTT/SEGGER_RTT_ASM_ARMv7M.s
)
set_source_files_properties(${ASM_SOURCES} PROPERTIES COMPILE_FLAGS "-x assembler-with-cpp")

# Build types
if("${CMAKE_BUILD_TYPE}" STREQUAL "Release")
    message(STATUS "Maximum optimization for speed")
    add_compile_options(-Ofast)
elseif("${CMAKE_BUILD_TYPE}" STREQUAL "RelWithDebInfo")
    message(STATUS "Maximum optimization for speed, debug info included")
    add_compile_options(-Ofast -g)
elseif("${CMAKE_BUILD_TYPE}" STREQUAL "MinSizeRel")
    message(STATUS "Maximum optimization for size")
    add_compile_options(-Os)
else()
    message(STATUS "Minimal optimization, debug info included")
    add_compile_options(-Og -g -gdwarf-2)
    add_definitions(-DESC_DEBUG) # ESC Debug
endif()

# build binary and hex file
add_executable(${PROJECT_NAME}.elf ${SOURCES} ${ASM_SOURCES} ${LINKER_SCRIPT})
set_target_properties(${PROJECT_NAME}.elf PROPERTIES
    OUTPUT_NAME ${FIRMWARE_NAME}.elf
    LINK_DEPENDS "${LINKER_SCRIPT}")
add_custom_target(dart_build_info
    COMMAND ${CMAKE_COMMAND} "-DOUTPUT=${PROJECT_BINARY_DIR}/dart_build.h"
            -P "${PROJECT_SOURCE_DIR}/cmake/dart_build.cmake"
    WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}"
    BYPRODUCTS "${PROJECT_BINARY_DIR}/dart_build.h"
    VERBATIM)
add_dependencies(${PROJECT_NAME}.elf dart_build_info)
target_include_directories(${PROJECT_NAME}.elf PRIVATE ${PROJECT_BINARY_DIR})
target_link_options(${PROJECT_NAME}.elf PRIVATE
    -Wl,--undefined=firmware_control_mode -Wl,--undefined=firmware_build_version
    -Wl,--undefined=firmware_build_time -Wl,--undefined=firmware_pid_capture)
target_link_libraries(${PROJECT_NAME}.elf CMSISDSP m ${AHRS_LIB}) # link DSP lib and math lib

add_custom_command(
    TARGET ${PROJECT_NAME}.elf POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -Oihex $<TARGET_FILE:${PROJECT_NAME}.elf> ${PROJECT_BINARY_DIR}/${FIRMWARE_NAME}.hex
    COMMAND ${CMAKE_OBJCOPY} -Obinary $<TARGET_FILE:${PROJECT_NAME}.elf> ${PROJECT_BINARY_DIR}/${FIRMWARE_NAME}.bin
    COMMENT "Building hex/bin and reporting executable size"
    COMMAND ${SIZE} $<TARGET_FILE:${PROJECT_NAME}.elf>
    VERBATIM
)
