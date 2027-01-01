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

message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Compiler options
set(STM32_MCU_FLAGS  "-mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard " )

#Linker options
set(STM32_LINKER_SCRIPT stm32h745xx_flash_CM7.ld)
set(STM32_LINKER_OPTION  )

# Set the project name
set(CMAKE_PROJECT_NAME PCAN_STM32H745I_CM7)
project(${CMAKE_PROJECT_NAME} VERSION 1.1.2)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Include mx-generated
include("mx-generated.cmake")


# In order to use CMake for cross-compiling
set(CMAKE_CXX_COMPILER_FORCED "true")

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    PCAN_PRO_FD=1
    INCLUDE_LIN_INTERFACE=1
)

# Enable CMake support for ASM and C languages
enable_language(C ASM)

set(CHERRY_USB ${CMAKE_CURRENT_SOURCE_DIR}/../Middlewares/Third_Party/CherryUSB)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/App/pcan
    ${CHERRY_USB}/common
    ${CHERRY_USB}/core
    ${CHERRY_USB}/port/dwc2
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/App/pcan/pcan_usb_device.c
    ${CHERRY_USB}/core/usbd_core.c
    ${CHERRY_USB}/port/dwc2/usb_dc_dwc2.c
    ${CHERRY_USB}/port/dwc2/usb_glue_st.c
    ${CMAKE_CURRENT_SOURCE_DIR}/App/pcan/pcanpro_can.c
    ${CMAKE_CURRENT_SOURCE_DIR}/App/pcan/pcanpro_fd_protocol.c
    ${CMAKE_CURRENT_SOURCE_DIR}/App/pcan/pcanpro_timestamp.c
    ${CMAKE_CURRENT_SOURCE_DIR}/App/pcan/pcanpro_led.c
)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined libraries
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Validate that STM32CubeMX code is compatible with C standard
if((CMAKE_C_STANDARD EQUAL 90) OR (CMAKE_C_STANDARD EQUAL 99))
    message(ERROR "Generated code requires C11 or higher")
endif()

# Generate .hex, .bin, and print firmware size after linking
add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${CMAKE_PROJECT_NAME}> $<TARGET_FILE_DIR:${CMAKE_PROJECT_NAME}>/${CMAKE_PROJECT_NAME}.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${CMAKE_PROJECT_NAME}> $<TARGET_FILE_DIR:${CMAKE_PROJECT_NAME}>/${CMAKE_PROJECT_NAME}.bin
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
    COMMENT "Generating ${CMAKE_PROJECT_NAME}.hex and ${CMAKE_PROJECT_NAME}.bin"
)










option(XCAN_DASHBOARD "Enable the STM32H745I-DISCO LVGL monitor" OFF)
if(XCAN_DASHBOARD)
    include(App/dashboard/dashboard.cmake)
endif()
