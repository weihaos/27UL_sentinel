cmake_minimum_required(VERSION 3.22)
set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_LIST_DIR}/shaobing_gimbal_board/basic_framework_mc02/cmake/gcc-arm-none-eabi.cmake"
    CACHE FILEPATH "STM32 cross-compiler")
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Debug CACHE STRING "Build type" FORCE)
endif()
project(Sentinel LANGUAGES C ASM)

add_subdirectory(shaobing_gimbal_board/basic_framework_mc02 gimbal)
add_subdirectory(shaobing_chassis_board/basic_framework_mc02 chassis)
