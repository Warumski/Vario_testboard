cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.0)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.0)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================

set(PICO_BOARD pico CACHE STRING "Board type")

include(pico_sdk_import.cmake)

project(X_VARIO C CXX ASM)

pico_sdk_init()

# Regenerated on every build (not just every CMake configure) so the
# embedded version always reflects the actual build time. Shared by both
# slot targets below — built once, included by both.
set(GENERATED_DIR ${CMAKE_CURRENT_BINARY_DIR}/generated)
add_custom_target(generate_version_header ALL
    COMMAND ${CMAKE_COMMAND} -DOUT=${GENERATED_DIR}/version.h -P ${CMAKE_CURRENT_LIST_DIR}/GenerateVersion.cmake
    BYPRODUCTS ${GENERATED_DIR}/version.h
    COMMENT "Generating version.h"
)

# Compile html_files/ into pico_fsdata.inc for the lwIP HTTP server (matches
# HTTPD_FSDATA_FILE in lwipopts.h) — called once below for X_VARIO_slotA; X_VARIO_slotB
# reuses the same generated output (pico_set_lwip_httpd_content has no
# per-target output override, so calling it twice would collide).

# --------------------------------------------------------------------+
# A/B slot target: builds X_VARIO.c/usb_descriptors.c at a specific flash
# origin. SLOT_ID: 0 = Slot A (0x10000000, the BOOTSEL/UF2 drag-and-drop
# target), 1 = Slot B (only ever reachable via boot_redirect.c's jump).
# --------------------------------------------------------------------+
function(x_vario_add_slot_target NAME SLOT_ID FLASH_ORIGIN FLASH_LENGTH OTHER_SLOT_ORIGIN)
    add_executable(${NAME}
        X_VARIO.c
        usb_descriptors.c
        boot_redirect.c
        flash_upload.c
        dhcp_server.c
        dns_server.c
        i2c_bus.c
        sensors.c
        vario.c
        imu_vert.c
        acc_cal.c
        fusion.c
        led.c
        buzzer.c
        dataflash.c
        pmic.c
    )

    pico_set_program_name(${NAME} "${NAME}")
    pico_set_program_version(${NAME} "0.1")

    add_dependencies(${NAME} generate_version_header)

    target_compile_definitions(${NAME} PRIVATE
        BOOT_SLOT_ID=${SLOT_ID}
        OTHER_SLOT_FLASH_ORIGIN=${OTHER_SLOT_ORIGIN}
        # Both slots are the same size in this layout, so this target's own
        # FLASH_LENGTH doubles as the other slot's length too — needed so
        # boot_redirect.c can bounds-check the other slot's vector table
        # before ever jumping into it.
        OTHER_SLOT_FLASH_LENGTH=${FLASH_LENGTH}
        # Single-core firmware: core1 is never started and stays parked
        # in the boot ROM, which never reads flash. Without this,
        # flash_safe_execute() refuses to run (PICO_ERROR_NOT_PERMITTED,
        # since core1 never called flash_safe_execute_core_init()) and
        # every upload and A/B flag write fails. Remove it if core1 is
        # ever used — see the note at the top of X_VARIO.c.
        PICO_FLASH_ASSUME_CORE1_SAFE=1
    )

    target_include_directories(${NAME} PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}                                  # Fixes tusb_config.h not found
        ${GENERATED_DIR}                                           # version.h, pico_fsdata.inc
    )

    target_link_libraries(${NAME} PRIVATE
        pico_stdlib
        hardware_watchdog # watchdog_reboot() for /reset, /flipslot and after an upload
        hardware_flash
        hardware_i2c      # VarioV1 sensor bus (i2c_bus.c)
        hardware_pio      # RGB LED (led.c, ws2812.pio)
        hardware_pwm      # piezo tone (buzzer.c)
        hardware_spi      # data flash (dataflash.c)
        pico_flash        # flash_safe_execute() for the upload and the A/B flag writes
        pico_multicore    # only multicore_reset_core1() before an A/B jump (boot_redirect.c)
        pico_lwip_http
        tinyusb_device
        tinyusb_board
        pico_lwip_nosys   # Provides arch/cc.h and lwIP system stubs
        pico_lwip         # <-- Adds lwIP include paths (lwip/init.h, etc.)
    )

    # ws2812.pio.h for the RGB LED — per-target OUTPUT_DIR, since the
    # default is shared by both slot targets and would collide.
    pico_generate_pio_header(${NAME} ${CMAKE_CURRENT_LIST_DIR}/ws2812.pio
        OUTPUT_DIR ${CMAKE_CURRENT_BINARY_DIR}/${NAME}_pio_generated
    )

    # Per-target flash origin override. Deliberately NOT using
    # pico_override_flash_size() here — that also shrinks
    # PICO_FLASH_SIZE_BYTES (the runtime bounds-check hardware_flash uses),
    # which would sabotage writing into the *other* slot. This shadow file
    # only overrides ORIGIN/LENGTH in the linker script; PICO_FLASH_SIZE_BYTES
    # stays at the board's true 2MB for both targets.
    set(FLASH_OVERRIDE_DIR ${CMAKE_CURRENT_BINARY_DIR}/${NAME}_flash_override)
    file(MAKE_DIRECTORY ${FLASH_OVERRIDE_DIR})
    file(WRITE ${FLASH_OVERRIDE_DIR}/pico_flash_region.ld
        "FLASH(rx) : ORIGIN = ${FLASH_ORIGIN}, LENGTH = ${FLASH_LENGTH}\n"
    )
    pico_add_linker_script_override_path(${NAME} ${FLASH_OVERRIDE_DIR})

    # No stdio output for now (no pins or USB-CDC claimed for it). USB is
    # taken by the network interface; UART stdio could be turned on here
    # (GP0/GP1 by default) once the X_VARIO hardware is known.
    pico_enable_stdio_uart(${NAME} 0)
    pico_enable_stdio_usb(${NAME} 0)

    pico_add_extra_outputs(${NAME})
endfunction()

# Flash layout (2MB total, base 0x10000000):
#   Slot A            0x10000000  512KB  (BOOTSEL/UF2 always writes here)
#   Boot flag sector   0x10080000    4KB
#   Slot B             0x10100000  512KB  (only reachable via boot_redirect.c)
#   (reserved)         0x10180000  ~1MB
x_vario_add_slot_target(X_VARIO_slotA 0 0x10000000 0x00080000 0x10100000)
x_vario_add_slot_target(X_VARIO_slotB 1 0x10100000 0x00080000 0x10000000)

pico_set_lwip_httpd_content(X_VARIO_slotA PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/html_files/index.html
    ${CMAKE_CURRENT_LIST_DIR}/html_files/status.shtml
)
add_dependencies(X_VARIO_slotB X_VARIO_slotA_pico_set_lwip_httpd_content)

find_package(Python3 COMPONENTS Interpreter)

# --------------------------------------------------------------------+
# The single distributed release artifact: X_VARIO_slotA.uf2 + X_VARIO_slotB.uf2
# concatenated into one file. UF2 blocks are self-describing (each one
# names its own target address), so this is valid byte-for-byte
# concatenation, not a special merge — see ConcatUf2.py. BOOTSEL-flashing
# this writes both slots at once (from a truly blank chip, or as a "reset
# both slots to known-good" recovery step); the web upload path (see
# flash_upload.h) has the browser pick out just the blocks for whichever
# slot is currently inactive before sending anything.
# --------------------------------------------------------------------+
if(Python3_FOUND)
    set(COMBINED_UF2 ${CMAKE_CURRENT_BINARY_DIR}/X_VARIO.uf2)
    add_custom_command(
        OUTPUT ${COMBINED_UF2}
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_LIST_DIR}/ConcatUf2.py ${COMBINED_UF2}
                ${CMAKE_CURRENT_BINARY_DIR}/X_VARIO_slotA.uf2 ${CMAKE_CURRENT_BINARY_DIR}/X_VARIO_slotB.uf2
        DEPENDS X_VARIO_slotA X_VARIO_slotB ${CMAKE_CURRENT_LIST_DIR}/ConcatUf2.py
        COMMENT "Combining X_VARIO_slotA.uf2 + X_VARIO_slotB.uf2 into X_VARIO.uf2 (the one file to distribute)"
    )
    add_custom_target(combined_uf2 ALL DEPENDS ${COMBINED_UF2})
else()
    message(WARNING "Python3 not found — skipping X_VARIO.uf2 (the single-file release artifact)")
endif()

# --------------------------------------------------------------------+
# Standalone "erase A/B boot flag" .uf2 — an absolute last resort, kept
# deliberately independent of the auto-rollback logic in boot_redirect.c
# (which is new and, unlike BOOTSEL itself, unproven). BOOTSEL-flashing
# this writes 4KB of blank (0xFF) data at the flag sector's address
# (0x10080000) — boot_redirect_maybe_jump() always treats a bad/missing
# magic there as "no flag set, just boot normally." Unlike the two slot
# targets, this isn't a real firmware image (no vector table, nothing
# executable) — it just overwrites that one sector and nothing else.
# --------------------------------------------------------------------+
if(Python3_FOUND)
    set(BLANK_FLAG_BIN ${CMAKE_CURRENT_BINARY_DIR}/erase_boot_flag.bin)
    set(BLANK_FLAG_UF2 ${CMAKE_CURRENT_BINARY_DIR}/erase_boot_flag.uf2)

    add_custom_command(
        OUTPUT ${BLANK_FLAG_BIN}
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_LIST_DIR}/GenerateBlankFlag.py ${BLANK_FLAG_BIN}
        DEPENDS ${CMAKE_CURRENT_LIST_DIR}/GenerateBlankFlag.py
        COMMENT "Generating blank A/B boot flag sector"
    )
    add_custom_command(
        OUTPUT ${BLANK_FLAG_UF2}
        COMMAND $<TARGET_FILE:picotool> uf2 convert ${BLANK_FLAG_BIN} -t bin ${BLANK_FLAG_UF2} -t uf2
                -o 0x10080000 --family rp2040
        DEPENDS ${BLANK_FLAG_BIN} picotool
        COMMENT "Converting to erase_boot_flag.uf2 (BOOTSEL-flash this to force-clear the A/B boot flag)"
    )
    add_custom_target(erase_boot_flag ALL DEPENDS ${BLANK_FLAG_UF2})
else()
    message(WARNING "Python3 not found — skipping erase_boot_flag.uf2 (the A/B boot flag escape hatch)")
endif()
