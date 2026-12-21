# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at http://mozilla.org/MPL/2.0/.

cmake_minimum_required(VERSION 3.14.0)
project(BoingTooth VERSION 2.2.0 LANGUAGES C ASM)

include(cmake/verstring.cmake)
include(cmake/btstack_patches.cmake)
include(cmake/sfd_headers.cmake)
include(cmake/wifipi.cmake)

set(AHI_SDK_INCLUDE_DIR "" CACHE PATH "Include root of the AHI developer files (contains devices/ahi.h)")
option(BT_WERROR "Treat warnings in BoingTooth's own code as errors" ON)

# ---- Emu68-tools components: headers only ---------------------------------------
# devicetree.resource and mailbox.resource ship .sfd files; gic400.library ships
# ready headers in include/.
set(BT_TP ${CMAKE_CURRENT_SOURCE_DIR}/third_party)
file(GLOB bt_dt_sfd   "${BT_TP}/devicetree.resource/sfd/*.sfd")
file(GLOB bt_mbox_sfd "${BT_TP}/mailbox.resource/sfd/*.sfd")
if(NOT bt_dt_sfd OR NOT bt_mbox_sfd OR NOT EXISTS ${BT_TP}/gic400.library/include)
    message(FATAL_ERROR "Emu68-tools components missing: run 'git submodule update --init --recursive'")
endif()
list(GET bt_dt_sfd 0 bt_dt_sfd)
list(GET bt_mbox_sfd 0 bt_mbox_sfd)
bt_sfd_headers(devicetree ${bt_dt_sfd}   ${CMAKE_BINARY_DIR}/gen/devicetree)
bt_sfd_headers(mailbox    ${bt_mbox_sfd} ${CMAKE_BINARY_DIR}/gen/mailbox)
add_library(bt_gic400_headers INTERFACE)
target_include_directories(bt_gic400_headers INTERFACE ${BT_TP}/gic400.library/include)

# ---- flags -------------------------------------------------------------------------
set(BT_CFLAGS  -Os -m68040 -fomit-frame-pointer -fno-common -ffreestanding)
set(BT_CONLY   -std=gnu99)
set(BT_WARN    -Wall -Wextra)
if(BT_WERROR)
    list(APPEND BT_WARN -Werror)
endif()
set(BT_LDFLAGS -s -ffreestanding -nostdlib -nostartfiles -Wl,-e,__start)
set(CMAKE_ASM_FLAGS "${CMAKE_ASM_FLAGS} -m68040")

# per-language compile options: C only flags must not reach the assembler
function(bt_options TARGET)
    target_compile_options(${TARGET} PRIVATE
        ${BT_CFLAGS} $<$<COMPILE_LANGUAGE:C>:${BT_CONLY}>)
endfunction()

# ---- package source lists --------------------------------------------------------
include(src/device/sources.cmake)
include(src/hw/sources.cmake)
include(src/port/sources.cmake)
include(src/core/sources.cmake)
include(src/hid/sources.cmake)
include(src/input/sources.cmake)
include(src/serial/sources.cmake)
include(src/audio/sources.cmake)
include(btserial/sources.cmake)
include(ahi/sources.cmake OPTIONAL)
include(obex/sources.cmake)

# ---- libc subset (every binary) ----------------------------------------------------
add_library(btcommon STATIC src/common/libc_min.c src/common/setjmp.S)
bt_options(btcommon)
target_compile_options(btcommon PRIVATE -fno-builtin -fno-tree-loop-distribute-patterns ${BT_WARN})
target_include_directories(btcommon PUBLIC src/common include)

# ---- BTstack (never modified; patched copies of some files, see cmake/) ---------------
bt_patch_btstack(BTSTACK_SOURCES "${BTSTACK_PATCHED_FILES}"
                 ${BT_TP}/btstack ${CMAKE_SOURCE_DIR}/patches/btstack
                 ${CMAKE_BINARY_DIR}/btstack_patched)
add_library(btstack STATIC ${BTSTACK_SOURCES})
bt_options(btstack)
target_compile_options(btstack PRIVATE -Wall -fno-builtin)
target_compile_definitions(btstack PUBLIC ${BTSTACK_DEFINES})
target_include_directories(btstack PUBLIC ${BTSTACK_INCLUDE_DIRS} src/port src/common include)
if(BT_PATCHED_INCLUDE_DIRS)
    target_include_directories(btstack PRIVATE ${BT_PATCHED_INCLUDE_DIRS})
endif()

# ---- boingtooth.device ----------------------------------------------------------------
bt_verstring(DEV_VER "boingtooth.device")
add_executable(boingtooth.device
    ${DEV_START_SOURCE}
    ${DEV_SOURCES} ${COMMON_DEVICE_SOURCES}
    ${HW_SOURCES} ${PORT_SOURCES} ${CORE_SOURCES} ${HID_SOURCES} ${INPUT_SOURCES}
    ${SER_SOURCES} ${AUD_SOURCES}
    ${DEV_END_SOURCE})
bt_options(boingtooth.device)
target_compile_options(boingtooth.device PRIVATE ${BT_WARN})
target_compile_definitions(boingtooth.device PRIVATE ${DEV_VER_DEFINES})
target_include_directories(boingtooth.device PRIVATE src src/device src/common include)
target_link_options(boingtooth.device PRIVATE ${BT_LDFLAGS})
target_link_libraries(boingtooth.device btstack btcommon
                      bt_devicetree_headers bt_mailbox_headers bt_gic400_headers amiga gcc)
foreach(gen bt_devicetree_headers_gen bt_mailbox_headers_gen)
    if(TARGET ${gen})
        add_dependencies(boingtooth.device ${gen})
    endif()
endforeach()
set_target_properties(boingtooth.device PROPERTIES SUFFIX "")

# ---- wifipi.device with the 3A+ fix (optional in the installer) ------------------------------
bt_wifipi(${BT_TP}/WiFiPi.device ${CMAKE_SOURCE_DIR}/patches/wifipi ${CMAKE_BINARY_DIR}/wifipi_patched)

# ---- btserial.device (P5) -------------------------------------------------------------------
bt_verstring(SERDEV_VER "btserial.device")
add_executable(btserial.device ${BTSERIAL_SOURCES})
bt_options(btserial.device)
target_compile_options(btserial.device PRIVATE ${BT_WARN})
target_compile_definitions(btserial.device PRIVATE ${SERDEV_VER_DEFINES})
target_include_directories(btserial.device PRIVATE src src/common btserial include)
target_link_options(btserial.device PRIVATE ${BT_LDFLAGS})
target_link_libraries(btserial.device btcommon amiga gcc)
set_target_properties(btserial.device PROPERTIES SUFFIX "")

# ---- boingtooth.audio (P6), only if its source list exists ---------------------------------
if(AHI_SOURCES)
    bt_verstring(AUDDEV_VER "boingtooth.audio")
    add_executable(boingtooth.audio ${AHI_SOURCES} ${AHI_CODEC_SOURCES})
    bt_options(boingtooth.audio)
    # The codec/PLC code (BTstack SBC/CVSD PLC, bta_dsp) uses float and double; libgcc has no
    # soft-float routines, so the 68040 FPU (always present under Emu68) is used.
    target_compile_options(boingtooth.audio PRIVATE ${BT_WARN} -mhard-float)
    target_compile_definitions(boingtooth.audio PRIVATE ${AUDDEV_VER_DEFINES} ${AHI_DEFINES})
    target_include_directories(boingtooth.audio PRIVATE src src/common ahi include ${AHI_INCLUDE_DIRS})
    if(AHI_SDK_INCLUDE_DIR)
        target_include_directories(boingtooth.audio SYSTEM PRIVATE ${AHI_SDK_INCLUDE_DIR})
    endif()
    target_link_options(boingtooth.audio PRIVATE ${BT_LDFLAGS} -mhard-float)
    target_link_libraries(boingtooth.audio btcommon amiga gcc)
    set_target_properties(boingtooth.audio PROPERTIES SUFFIX "")

    # AHI mode file: the raw .text bytes of the compiled constant
    if(AHI_MODEFILE_SOURCE)
        set(AHI_MODEFILE_INCLUDES "")
        if(AHI_SDK_INCLUDE_DIR)
            set(AHI_MODEFILE_INCLUDES -I${AHI_SDK_INCLUDE_DIR})
        endif()
        add_custom_command(OUTPUT ${CMAKE_BINARY_DIR}/BOINGTOOTH
            COMMAND ${CMAKE_C_COMPILER} -m68040 -Os -c -x c ${AHI_MODEFILE_SOURCE}
                    ${AHI_MODEFILE_INCLUDES}
                    -o ${CMAKE_BINARY_DIR}/modefile.o
            COMMAND ${CMAKE_OBJCOPY} -O binary -j .text ${CMAKE_BINARY_DIR}/modefile.o ${CMAKE_BINARY_DIR}/BOINGTOOTH
            DEPENDS ${AHI_MODEFILE_SOURCE}
            COMMENT "AHI mode file BOINGTOOTH"
            VERBATIM)
        add_custom_target(ahi_modefile ALL DEPENDS ${CMAKE_BINARY_DIR}/BOINGTOOTH)
    endif()
endif()

# ---- C:BoingTooth and SYS:Prefs/BoingTooth (same output name, separate directories) -------------
bt_verstring(CLI_VER "BoingTooth")
add_executable(bt_cli tools/entry.S tools/startup.c tools/boingtooth.c tools/btclient.c)
bt_options(bt_cli)
target_compile_options(bt_cli PRIVATE ${BT_WARN})
target_compile_definitions(bt_cli PRIVATE ${CLI_VER_DEFINES})
target_include_directories(bt_cli PRIVATE tools src/common include)
target_link_options(bt_cli PRIVATE ${BT_LDFLAGS})
target_link_libraries(bt_cli btcommon amiga gcc)
set_target_properties(bt_cli PROPERTIES OUTPUT_NAME BoingTooth SUFFIX ""
                      RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/C)

bt_verstring(PREFS_VER "BoingTooth Preferences")
add_executable(bt_prefs tools/entry.S tools/startup.c tools/btclient.c prefs/main.c prefs/layout.c
               prefs/gui.c prefs/devlist.c prefs/btio.c prefs/pairdlg.c prefs/devwin.c
               prefs/setwin.c prefs/obxwin.c tools/obxprefs.c)
bt_options(bt_prefs)
target_compile_options(bt_prefs PRIVATE ${BT_WARN})
target_compile_definitions(bt_prefs PRIVATE ${PREFS_VER_DEFINES})
target_include_directories(bt_prefs PRIVATE prefs tools src/common include)
target_link_options(bt_prefs PRIVATE ${BT_LDFLAGS})
target_link_libraries(bt_prefs btcommon amiga gcc)
set_target_properties(bt_prefs PROPERTIES OUTPUT_NAME BoingTooth SUFFIX ""
                      RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/Prefs)

# ---- C:BTProbeCM5 (branch cm5-experimental: BCM2712 hardware probe, not installed) ------------
bt_verstring(PROBE_VER "BTProbeCM5")
add_executable(bt_probecm5 tools/entry.S tools/startup.c tools/btprobecm5.c)
bt_options(bt_probecm5)
target_compile_options(bt_probecm5 PRIVATE ${BT_WARN})
target_compile_definitions(bt_probecm5 PRIVATE ${PROBE_VER_DEFINES})
target_include_directories(bt_probecm5 PRIVATE tools src/common include)
target_link_options(bt_probecm5 PRIVATE ${BT_LDFLAGS})
target_link_libraries(bt_probecm5 btcommon bt_devicetree_headers bt_gic400_headers amiga gcc)
if(TARGET bt_devicetree_headers_gen)
    add_dependencies(bt_probecm5 bt_devicetree_headers_gen)
endif()
set_target_properties(bt_probecm5 PROPERTIES OUTPUT_NAME BTProbeCM5 SUFFIX ""
                      RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/C)

# ---- C:BTObex (P8, file exchange) ------------------------------------------------------------
# BTstack's OBEX files are compiled into the program with obex/btstack_config.h (obex/ first in
# the include path), never modified.
bt_verstring(OBX_VER "BTObex")
add_executable(bt_obex tools/entry.S tools/startup.c tools/btclient.c
               ${OBX_SOURCES} ${OBX_BTSTACK_SOURCES})
bt_options(bt_obex)
target_compile_options(bt_obex PRIVATE $<$<COMPILE_LANGUAGE:C>:-fno-builtin>)
set_source_files_properties(${OBX_SOURCES} PROPERTIES COMPILE_OPTIONS "${BT_WARN}")
set_source_files_properties(${OBX_BTSTACK_SOURCES} PROPERTIES COMPILE_OPTIONS "-Wall")
target_compile_definitions(bt_obex PRIVATE ${OBX_VER_DEFINES} ${BTSTACK_DEFINES})
target_include_directories(bt_obex PRIVATE ${OBX_INCLUDE_DIRS})
target_link_options(bt_obex PRIVATE ${BT_LDFLAGS})
target_link_libraries(bt_obex btcommon amiga gcc)
set_target_properties(bt_obex PROPERTIES OUTPUT_NAME BTObex SUFFIX ""
                      RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/C)

# ---- installation tree = the archive layout (prefix BoingTooth/) ------------------------------
install(PROGRAMS $<TARGET_FILE:boingtooth.device> $<TARGET_FILE:btserial.device>
        DESTINATION BoingTooth/Devs)
if(TARGET boingtooth.audio)
    install(PROGRAMS $<TARGET_FILE:boingtooth.audio> DESTINATION BoingTooth/Devs/AHI)
    if(AHI_MODEFILE_SOURCE)
        install(FILES ${CMAKE_BINARY_DIR}/BOINGTOOTH DESTINATION BoingTooth/Devs/AudioModes)
    endif()
endif()
install(PROGRAMS $<TARGET_FILE:bt_cli> $<TARGET_FILE:bt_obex> DESTINATION BoingTooth/C)
install(FILES obex/BTObex.info DESTINATION BoingTooth/C)
install(PROGRAMS $<TARGET_FILE:bt_prefs> DESTINATION BoingTooth/Prefs)
install(FILES prefs/BoingTooth.info DESTINATION BoingTooth/Prefs)
install(FILES install/Install-BoingTooth install/Install-BoingTooth.info DESTINATION BoingTooth)
install(FILES README.md LICENSE install/BoingTooth.readme install/btserial.config
        DESTINATION BoingTooth/Docs)
install(FILES third_party/btstack/LICENSE DESTINATION BoingTooth/Docs RENAME LICENSE.BTstack)
install(FILES third_party/btstack/3rd-party/micro-ecc/LICENSE.txt
        DESTINATION BoingTooth/Docs RENAME LICENSE.micro-ecc)
install(FILES install/licenses/Apache-2.0.txt DESTINATION BoingTooth/Docs RENAME LICENSE.Apache-2.0)
# Chip firmware (unmodified, Cypress EULA, not MPL-2.0): firmware/ of the repository
install(DIRECTORY firmware/ DESTINATION BoingTooth/Devs/Firmware/BoingTooth
        FILES_MATCHING PATTERN "*.hcd" PATTERN "LICENSE.cypress")
install(FILES firmware/LICENSE.cypress DESTINATION BoingTooth/Docs)
install(FILES firmware/README.md DESTINATION BoingTooth/Docs RENAME Firmware-README.md)
# WiFiPi.device (MPL 2.0): the binary, and the source of the change (MPL section 3.2)
if(TARGET wifipi.device)
    install(PROGRAMS $<TARGET_FILE:wifipi.device> DESTINATION BoingTooth/Devs/Networks)
    file(GLOB bt_wp_patches ${CMAKE_SOURCE_DIR}/patches/wifipi/*.patch)
    install(FILES ${bt_wp_patches} install/WiFiPi-README.txt DESTINATION BoingTooth/Docs/WiFiPi)
endif()
