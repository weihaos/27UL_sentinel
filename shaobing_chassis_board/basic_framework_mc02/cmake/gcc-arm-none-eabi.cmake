# Used both by CLion's default Debug profile and by the Ninja presets.
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

# GCC_PATH optionally points to the Arm toolchain bin directory.
find_program(ARM_GCC arm-none-eabi-gcc HINTS "$ENV{GCC_PATH}" REQUIRED)
get_filename_component(arm_bin "${ARM_GCC}" DIRECTORY)
find_program(ARM_OBJCOPY arm-none-eabi-objcopy HINTS "${arm_bin}" REQUIRED)
find_program(ARM_SIZE arm-none-eabi-size HINTS "${arm_bin}" REQUIRED)
set(CMAKE_C_COMPILER "${ARM_GCC}")
set(CMAKE_ASM_COMPILER "${ARM_GCC}")
