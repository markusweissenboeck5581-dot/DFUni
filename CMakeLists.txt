# SPDX-FileCopyrightText: 2026 Markus Weissenböck
# SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial

cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()

set(PICO_BOARD pico2 CACHE STRING "Board type")

include(pico_sdk_import.cmake)

project(DFUni C CXX ASM)

pico_sdk_init()

add_executable(DFUni
        DFUni.c
        src/dfuni_ctrl_bus.c
        src/dfuni_dac_driver.c
        src/drivers/drv_cirrus.c
        src/drivers/drv_akm.c
        src/drivers/drv_ess.c
        src/drivers/drv_ti_bb.c
        src/drivers/drv_analog_dev.c
        src/drivers/drv_wolfson.c
        src/drivers/drv_rohm.c
        src/drivers/drv_npc.c
        src/ssd1309.c
        src/rotary_encoder.c
        src/volume_pot.c
        src/event_log.c
        src/tcxo_ctrl.c
)

pico_set_program_name(DFUni "DFUni")
pico_set_program_version(DFUni "0.1")

pico_generate_pio_header(DFUni ${CMAKE_CURRENT_LIST_DIR}/pio/i2s_slave_in.pio)
pico_generate_pio_header(DFUni ${CMAKE_CURRENT_LIST_DIR}/pio/mclk_out.pio)
pico_generate_pio_header(DFUni ${CMAKE_CURRENT_LIST_DIR}/pio/lrclk_measure.pio)

pico_enable_stdio_uart(DFUni 1)
pico_enable_stdio_usb(DFUni 0)

target_compile_definitions(DFUni PRIVATE
        PICO_FLASH_SPI_CLKDIV=5
        PICO_DOUBLE_IN_RAM=1
        PICO_FLOAT_IN_RAM=1
        PICO_DEFAULT_UART_TX_PIN=16
        PICO_DEFAULT_UART_RX_PIN=17
)

target_compile_options(DFUni PRIVATE -Wall -Wextra)

target_include_directories(DFUni PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
        ${CMAKE_CURRENT_LIST_DIR}/src
)

target_link_libraries(DFUni
        pico_stdlib
        hardware_adc
        hardware_i2c
        hardware_spi
        hardware_dma
        hardware_pio
        hardware_clocks
        hardware_flash
        hardware_watchdog
)

pico_add_extra_outputs(DFUni)
