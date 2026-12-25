cmake_minimum_required(VERSION 3.22)

################################## BASE SETUP ##################################

include("${CMAKE_CURRENT_SOURCE_DIR}/base-setup.cmake")

string(TOLOWER ${DEVICE} STM32_DEVICE_LC)
string(TOUPPER ${DEVICE} STM32_DEVICE_UC)

set(c_target "STM32F103xB")

# Toolchain
include("${CMAKE_CURRENT_LIST_DIR}/cmake/gcc-arm-none-eabi.cmake")

################################## PROJECT SETUP ################################

project(${PROJECT_NAME}
    VERSION ${VER}
    DESCRIPTION "${DESC}"
    LANGUAGES C CXX ASM
)

set(CMAKE_C_STANDARD 11 CACHE STRING "C standard")
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

set(CMAKE_CXX_STANDARD 20 CACHE STRING "C++ standard")
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_BUILD_TYPE Debug)

message(STATUS "Project: ${PROJECT_NAME}")
message(STATUS "Device: ${DEVICE}")
message(STATUS "Build type: ${CMAKE_BUILD_TYPE}")

############################# MCU / CPU parameters + CMSIS #####################

set(CMSIS_DEVICE_DIR
    ${CMAKE_SOURCE_DIR}/CMSIS/Device/ST/STM32F1xx
)

# Linker script
set(linker_script_SRC
    ${CMAKE_SOURCE_DIR}/linker/${STM32_DEVICE_LC}.ld
)

# Add sources to executable
list(APPEND sources_SRCS
    ${CMSIS_DEVICE_DIR}/Source/Templates/gcc/startup_stm32f103xb.s
    ${CMSIS_DEVICE_DIR}/Source/Templates/system_stm32f1xx.c

    ${CMAKE_SOURCE_DIR}/no_system_files/sysmem.c
    ${CMAKE_SOURCE_DIR}/no_system_files/syscalls.c
)

################################## TARGET DEFINITIONS ##########################

add_executable(${CMAKE_PROJECT_NAME})

target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${sources_SRCS})

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${include_DIRS}
)

target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    ${symbols_SYMB}
    ${c_target}
    ${STM32_DEVICE_UC}

    $<$<COMPILE_LANGUAGE:C>:${symbols_c_SYMB}>
    $<$<COMPILE_LANGUAGE:CXX>:${symbols_cxx_SYMB}>
    $<$<COMPILE_LANGUAGE:ASM>:${symbols_asm_SYMB}>
)

################################## COMPILER OPTIONS ############################

target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE
    ${cpu_PARAMS}
    ${compiler_OPTS}

    -Wall
    -Wextra
    -Wpedantic
    -Wno-unused-parameter

    "$<$<CONFIG:Debug>:-Og;-g3;-ggdb>"
    "$<$<CONFIG:Release>:-Os;-g0>"
)

################################## LINK OPTIONS ################################

target_link_libraries(${CMAKE_PROJECT_NAME} PRIVATE
    ${link_LIBS}
    m
)

target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
    -T${linker_script_SRC}

    ${cpu_PARAMS}
    ${linker_OPTS}

    "-Wl,-Map=${CMAKE_PROJECT_NAME}.map"
    "-Wl,--gc-sections"
    "-Wl,--print-memory-usage"
    "--specs=nosys.specs"

    # Enable when printf float formatting is needed
    # "-u" "_printf_float"
)

# Relink when linker script changes
set_property(TARGET ${CMAKE_PROJECT_NAME}
    APPEND PROPERTY LINK_DEPENDS ${linker_script_SRC}
)

################################## POST BUILD ##################################

add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${CMAKE_PROJECT_NAME}>

    COMMAND ${CMAKE_OBJCOPY} -O ihex
        $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
        ${CMAKE_PROJECT_NAME}.hex

    COMMAND ${CMAKE_OBJCOPY} -O binary
        $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
        ${CMAKE_PROJECT_NAME}.bin

    COMMAND ${CMAKE_OBJDUMP} -d -S
        $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
        > ${CMAKE_PROJECT_NAME}.dis
)