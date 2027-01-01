# The board archive supplies the BSP and the LCD/SDRAM modules omitted from
# the base firmware. Only the optional CM7 dashboard fetches dependencies.
include(FetchContent)
if(POLICY CMP0135)
    cmake_policy(SET CMP0135 NEW)
endif()
FetchContent_Declare(xcan_board
    URL https://codeload.github.com/lvgl/lv_port_stm32h745i_disco/tar.gz/f2a7044165bed57ff262d84a0a2b9328dc69c75b
    URL_HASH SHA256=542f3a4b2d04884eb02e7a938bf8852b0b354c27ff76ab368f2251f8ece1ac9e
    SOURCE_SUBDIR xcan_sources_only)
FetchContent_Declare(xcan_lvgl
    URL https://codeload.github.com/lvgl/lvgl/tar.gz/refs/tags/v8.3.11
    URL_HASH SHA256=83b7325a4b78cbb19a39f3ac75346c8086926d7faeab5ff2d825c20da0bbdb46
    SOURCE_SUBDIR xcan_sources_only)
FetchContent_MakeAvailable(xcan_board xcan_lvgl)

set(board ${xcan_board_SOURCE_DIR}/CM7)
set(bsp ${board}/Drivers/BSP)
set(hal ${xcan_board_SOURCE_DIR}/Drivers/STM32H7xx_HAL_Driver)
set(ui ${CMAKE_CURRENT_SOURCE_DIR}/App/dashboard)
# Keep the project's CMSIS, HAL and HAL configuration first in the search path.
target_include_directories(stm32cubemx INTERFACE ${hal}/Inc)
target_compile_definitions(stm32cubemx INTERFACE XCAN_DASHBOARD=1
    HAL_SDRAM_MODULE_ENABLED HAL_LTDC_MODULE_ENABLED HAL_DMA2D_MODULE_ENABLED)

file(GLOB_RECURSE lv_sources CONFIGURE_DEPENDS "${xcan_lvgl_SOURCE_DIR}/src/*.c")
add_library(xcan_widgets STATIC ${lv_sources})
target_compile_definitions(xcan_widgets PUBLIC LV_CONF_INCLUDE_SIMPLE)
target_include_directories(xcan_widgets PUBLIC ${ui} ${xcan_lvgl_SOURCE_DIR})
target_link_libraries(${CMAKE_PROJECT_NAME} xcan_widgets)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${bsp}/STM32H745I-DISCO ${bsp}/Components/Common)
# Expose only the BSP configuration headers, never the example's main.h or HAL config.
foreach(name stm32h745i_discovery_conf mt48lc4m32b2_conf ft5336_conf)
    configure_file(${board}/Core/Inc/${name}.h ${CMAKE_CURRENT_BINARY_DIR}/lcd/${name}.h COPYONLY)
endforeach()
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_BINARY_DIR}/lcd)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${ui}/dashboard.c
    ${bsp}/STM32H745I-DISCO/stm32h745i_discovery_lcd.c
    ${bsp}/STM32H745I-DISCO/stm32h745i_discovery_sdram.c
    ${bsp}/STM32H745I-DISCO/stm32h745i_discovery_bus.c
    ${bsp}/Components/ft5336/ft5336.c
    ${bsp}/Components/ft5336/ft5336_reg.c
    ${bsp}/Components/mt48lc4m32b2/mt48lc4m32b2.c
    ${hal}/Src/stm32h7xx_hal_sdram.c
    ${hal}/Src/stm32h7xx_ll_fmc.c
    ${hal}/Src/stm32h7xx_hal_ltdc.c
    ${hal}/Src/stm32h7xx_hal_ltdc_ex.c
    ${hal}/Src/stm32h7xx_hal_dma2d.c)
