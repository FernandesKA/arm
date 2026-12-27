cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME arm)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/servo_protocol.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/servo_logic.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/event_log.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/stepper.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
    -T "${CMAKE_SOURCE_DIR}/STM32F411XX_FLASH.ld"
)
set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES
    LINK_DEPENDS "${CMAKE_SOURCE_DIR}/STM32F411XX_FLASH.ld"
)

# Standalone UART bootloader (sectors 0-1, app starts at 0x08008000)
add_executable(bootloader
    Bootloader/Src/main.c
    Bootloader/Src/system_boot.c
    startup_stm32f411xe.s
)
target_include_directories(bootloader PRIVATE
    Drivers/CMSIS/Include
    Drivers/CMSIS/Device/ST/STM32F4xx/Include
)
target_compile_definitions(bootloader PRIVATE STM32F411xE)
target_link_options(bootloader PRIVATE
    -T "${CMAKE_SOURCE_DIR}/Bootloader/STM32F411XX_BOOT.ld"
)
set_target_properties(bootloader PROPERTIES
    LINK_DEPENDS "${CMAKE_SOURCE_DIR}/Bootloader/STM32F411XX_BOOT.ld"
)
