cmake_minimum_required(VERSION 3.22)
set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_LIST_DIR}/cmake/gcc-arm-none-eabi.cmake"
    CACHE FILEPATH "STM32 cross-compiler")
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Debug CACHE STRING "Build type" FORCE)
endif()
if(CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
    project(Sentinel_chassis LANGUAGES C ASM)
endif()

set(firmware Sentinel_chassis)
set(linker_script "${CMAKE_CURRENT_SOURCE_DIR}/STM32H723VGTx_FLASH.ld")
set(dsp "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/CMSIS/DSP/Lib/GCC/libarm_cortexM7lfdp_math.a")
set(arch -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard)

add_executable(${firmware})
include(cmake/firmware.cmake)
# invSqrt reinterprets float storage as long. Do not optimize it under strict aliasing.
set_source_files_properties(modules/algorithm/QuaternionEKF.c PROPERTIES
    COMPILE_OPTIONS "-fno-strict-aliasing")
set_target_properties(${firmware} PROPERTIES SUFFIX ".elf" LINK_DEPENDS "${linker_script}")
target_compile_features(${firmware} PRIVATE c_std_11)
target_compile_definitions(${firmware} PRIVATE
    USE_HAL_DRIVER STM32H723xx ARM_MATH_CM7 DISABLE_LOG_SYSTEM)
target_compile_options(${firmware} PRIVATE
    ${arch} -Wall -ffunction-sections -fdata-sections
    # Keep __FILE__ relative as in Make, but preserve full paths for GDB.
    "-fmacro-prefix-map=${CMAKE_CURRENT_SOURCE_DIR}/="
    "$<$<CONFIG:Debug>:-Og;-g;-gdwarf-2>"
    "$<$<COMPILE_LANGUAGE:ASM>:-x;assembler-with-cpp>")
target_link_options(${firmware} PRIVATE
    ${arch} --specs=nano.specs "-T${linker_script}"
    "-Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/${firmware}.map,--cref"
    -Wl,--gc-sections,--print-memory-usage)
target_link_libraries(${firmware} PRIVATE c m nosys "${dsp}")

add_custom_command(TARGET ${firmware} POST_BUILD
    BYPRODUCTS "${firmware}.hex" "${firmware}.bin" "${firmware}.map"
    COMMAND "${ARM_SIZE}" "$<TARGET_FILE:${firmware}>"
    COMMAND "${ARM_OBJCOPY}" -O ihex "$<TARGET_FILE:${firmware}>" "${firmware}.hex"
    COMMAND "${ARM_OBJCOPY}" -O binary -S "$<TARGET_FILE:${firmware}>" "${firmware}.bin"
    VERBATIM)

# Explicit opt-in only. CLion Run/Debug uses its own OpenOCD server and the same cfg.
find_program(OPENOCD_EXECUTABLE openocd)
if(OPENOCD_EXECUTABLE)
    add_custom_target(flash_chassis
        COMMAND "${OPENOCD_EXECUTABLE}" -f "${CMAKE_CURRENT_SOURCE_DIR}/daplink.cfg"
                -c "program {$<TARGET_FILE:${firmware}>} verify reset exit"
        DEPENDS ${firmware} USES_TERMINAL VERBATIM)
endif()
