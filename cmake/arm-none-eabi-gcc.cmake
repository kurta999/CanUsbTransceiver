# ------------------------------------------------------------------------------
# CMake toolchain file for the GNU Arm Embedded Toolchain (arm-none-eabi).
#
# Usage:
#   cmake -B build -G Ninja -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-gcc.cmake
#
# The toolchain is located on PATH by default. Point CMake at a specific
# installation with -DTOOLCHAIN_PREFIX=/path/to/gcc-arm-none-eabi (the directory
# that contains bin/arm-none-eabi-gcc).
# ------------------------------------------------------------------------------

set(CMAKE_SYSTEM_NAME               Generic)
set(CMAKE_SYSTEM_PROCESSOR          arm)

# Never try to run a Cortex-M binary on the build host.
set(CMAKE_TRY_COMPILE_TARGET_TYPE   STATIC_LIBRARY)

if(WIN32)
    set(TOOLCHAIN_SUFFIX ".exe")
else()
    set(TOOLCHAIN_SUFFIX "")
endif()

if(DEFINED TOOLCHAIN_PREFIX)
    set(TOOLCHAIN_BIN "${TOOLCHAIN_PREFIX}/bin/")
else()
    set(TOOLCHAIN_BIN "")
endif()

set(CMAKE_C_COMPILER    ${TOOLCHAIN_BIN}arm-none-eabi-gcc${TOOLCHAIN_SUFFIX})
set(CMAKE_ASM_COMPILER  ${CMAKE_C_COMPILER})
set(CMAKE_CXX_COMPILER  ${TOOLCHAIN_BIN}arm-none-eabi-g++${TOOLCHAIN_SUFFIX})
set(CMAKE_OBJCOPY       ${TOOLCHAIN_BIN}arm-none-eabi-objcopy${TOOLCHAIN_SUFFIX} CACHE FILEPATH "objcopy")
set(CMAKE_SIZE          ${TOOLCHAIN_BIN}arm-none-eabi-size${TOOLCHAIN_SUFFIX}    CACHE FILEPATH "size")

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM   NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY   ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE   ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE   ONLY)
