# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at http://mozilla.org/MPL/2.0/.

# P1, Raspberry Pi hardware layer. Compiled into boingtooth.device.
# The interrupt and reset handler stubs are top-level asm() blocks in
# hw_irq.c and hw_main.c; there are no separate assembler files.
set(HW_SOURCES
    ${CMAKE_CURRENT_LIST_DIR}/hw_main.c
    ${CMAKE_CURRENT_LIST_DIR}/hw_models.c
    ${CMAKE_CURRENT_LIST_DIR}/hw_dt.c
    ${CMAKE_CURRENT_LIST_DIR}/hw_mbox.c
    ${CMAKE_CURRENT_LIST_DIR}/hw_time.c
    ${CMAKE_CURRENT_LIST_DIR}/hw_gpio.c
    ${CMAKE_CURRENT_LIST_DIR}/hw_bcm2712.c
    ${CMAKE_CURRENT_LIST_DIR}/hw_clock.c
    ${CMAKE_CURRENT_LIST_DIR}/hw_power.c
    ${CMAKE_CURRENT_LIST_DIR}/hw_uart.c
    ${CMAKE_CURRENT_LIST_DIR}/hw_pl011.c
    ${CMAKE_CURRENT_LIST_DIR}/hw_ns16550.c
    ${CMAKE_CURRENT_LIST_DIR}/hw_pio.c
    ${CMAKE_CURRENT_LIST_DIR}/hw_irq.c
    ${CMAKE_CURRENT_LIST_DIR}/hw_dma.c
)
