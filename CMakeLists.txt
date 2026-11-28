cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if (NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif ()

# Set the project name
set(CMAKE_PROJECT_NAME FOC_QD4310)

# Include toolchain file
include("cmake/gcc-arm-none-eabi.cmake")

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

add_subdirectory(UserLib/QDrive)
add_subdirectory(UserLib/QD4310)
add_subdirectory(UserLib/PID)
add_subdirectory(UserLib/LetterShell)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
        # Add user defined library search paths
)

file(GLOB_RECURSE APPLICATION_SOURCES "./Applications/*.c" "./Applications/*.cpp")
file(GLOB_RECURSE BSP_SOURCES "./BSP/*.c" "./BSP/*.cpp")

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        # Add user sources here
        ${APPLICATION_SOURCES}
        ${BSP_SOURCES}
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
        # Add user defined include paths
        Applications/Inc/
        BSP/
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        # Add user defined symbols
)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
        stm32cubemx

        # Add user defined libraries
        QDrive
        qd4310
        pid
        LetterShell
)

target_include_directories(QDrive PUBLIC
        ${CMAKE_SOURCE_DIR}/Applications/Inc
        ${CMAKE_SOURCE_DIR}/BSP
)

target_link_libraries(QDrive stm32cubemx)

target_include_directories(LetterShell PUBLIC
        ${CMAKE_SOURCE_DIR}/Applications/Inc
)

target_compile_definitions(LetterShell PUBLIC
        SHELL_CFG_USER="shell_cfg_user.h"
)

target_link_libraries(LetterShell PUBLIC
        stm32cubemx
)

target_compile_options(LetterShell PRIVATE
        -Os
)

# 查找 UserLib 下的所有源文件
file(GLOB_RECURSE USERLIB_SOURCES "Applications/*.*" "BSP/*.*")

# 为每个 UserLib 源文件添加编译选项 -include public.h
foreach (SRC ${USERLIB_SOURCES})
    set_source_files_properties(${SRC} PROPERTIES COMPILE_OPTIONS "-include;sys_public.h")
endforeach ()

add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${CMAKE_PROJECT_NAME}.bin
        COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${CMAKE_PROJECT_NAME}.hex
)
