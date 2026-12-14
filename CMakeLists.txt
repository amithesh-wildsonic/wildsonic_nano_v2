# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.20.0)

# SD card bus: SPI on STM32WB55CGU6
set(SD_BUS "spi" CACHE STRING "SD card bus: spi")
option(FORMAT_SD_CARD "Build one-shot SD exFAT formatter instead of recorder" OFF)
option(WB55_BOOTSTRAP "Build minimal WB55 console bring-up firmware" OFF)
option(WB55_BLE_BEACON "Build minimal WB55 1-second BLE beacon + Stop 2 firmware" OFF)

# This project carries its own board definition for the Ubyte module.
list(APPEND BOARD_ROOT ${CMAKE_CURRENT_SOURCE_DIR})

if(WB55_BOOTSTRAP)
  # Keep the first board/toolchain validation independent from the copied
  # STM32L4 application configuration and hardware sources.
  set(CONF_FILE ${CMAKE_CURRENT_SOURCE_DIR}/configs/wb55_bootstrap.conf
      CACHE STRING "WB55 bootstrap configuration" FORCE)
  # With Workbench/west active, modules are discovered from the workspace.
  # Provide just the MCU-required modules for direct CMake use without west.
  if(NOT ZEPHYR_MODULES AND DEFINED ENV{ZEPHYR_BASE})
    set(ZEPHYR_MODULES
      $ENV{ZEPHYR_BASE}/../modules/hal/cmsis
      $ENV{ZEPHYR_BASE}/../modules/hal/cmsis_6
      $ENV{ZEPHYR_BASE}/../modules/hal/stm32
      $ENV{ZEPHYR_BASE}/../modules/crypto/mbedtls
    )
  endif()
elseif(WB55_BLE_BEACON)
  set(CONF_FILE ${CMAKE_CURRENT_SOURCE_DIR}/configs/wb55_ble_beacon.conf
      CACHE STRING "WB55 1s BLE beacon configuration" FORCE)
endif()

string(REPLACE "/" "_" BOARD_FLAT "${BOARD}")
set(SD_OVERLAY ${CMAKE_CURRENT_SOURCE_DIR}/sd/${SD_BUS}_${BOARD_FLAT}.overlay)
if(NOT EXISTS ${SD_OVERLAY})
  # Zephyr 4.x qualified board targets append the SoC qualifier, while this
  # application keeps the shared overlay named after the board itself.
  string(REGEX REPLACE "/.*$" "" BOARD_NAME "${BOARD}")
  set(SD_OVERLAY ${CMAKE_CURRENT_SOURCE_DIR}/sd/${SD_BUS}_${BOARD_NAME}.overlay)
endif()
if(WB55_BOOTSTRAP OR WB55_BLE_BEACON)
  message(STATUS "WB55 minimal profile: SD overlays and recorder sources are disabled")
elseif(EXISTS ${SD_OVERLAY})
  list(APPEND EXTRA_DTC_OVERLAY_FILE ${SD_OVERLAY})
else()
  message(WARNING "No SD overlay ${SD_OVERLAY}; add one or define the 'SD' disk yourself")
endif()

# Add application-local devicetree bindings (including the BQ34110 node).
list(APPEND DTS_ROOT ${CMAKE_CURRENT_SOURCE_DIR})
if((WB55_BOOTSTRAP OR WB55_BLE_BEACON) AND DEFINED ENV{ZEPHYR_BASE})
  # The WB55 package pinctrl include is supplied by hal_stm32's DTS root.
  # Add it explicitly for this app because this workspace may not have west's
  # module discovery environment activated in the invoking editor.
  list(APPEND DTS_ROOT $ENV{ZEPHYR_BASE}/../modules/hal/stm32)
endif()

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(wildsonic_stm32_recorder)

if(WB55_BOOTSTRAP)
  target_sources(app PRIVATE src/wb55_bootstrap.c)
elseif(WB55_BLE_BEACON)
  target_sources(app PRIVATE src/wb55_ble_beacon.c)
elseif(FORMAT_SD_CARD)
  message(WARNING "FORMAT_SD_CARD=ON: formatter firmware WILL ERASE the SD card on boot")
  target_sources(app PRIVATE src/format_sd.c)
else()
  execute_process(
    COMMAND git -C ${CMAKE_CURRENT_SOURCE_DIR}/.. rev-parse --short=12 HEAD
    OUTPUT_VARIABLE WILDSONIC_GIT_COMMIT
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
  )
  if(NOT WILDSONIC_GIT_COMMIT)
    set(WILDSONIC_GIT_COMMIT "unknown")
  endif()
  execute_process(
    COMMAND git -C ${CMAKE_CURRENT_SOURCE_DIR}/.. rev-parse --abbrev-ref HEAD
    OUTPUT_VARIABLE WILDSONIC_GIT_BRANCH
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
  )
  if(NOT WILDSONIC_GIT_BRANCH)
    set(WILDSONIC_GIT_BRANCH "unknown")
  endif()

  target_sources(app PRIVATE
    src/main.c
    src/recorder.c
    src/wav.c
    src/audio_in_stm32l4.c
    src/audio_format.c
    src/rate_check.c
    src/psram_is66wvs.c
    src/psram_staging.c
    src/dsp.c
    src/rtc_sleep.c
    src/rtc_calendar.c
    src/scheduler.c
    src/console.c
    src/config_store.c
    src/board_serial.c
    src/battery_monitor.c
    src/led_indicator.c
    src/ble_comm_wb55.c
    src/scheduler_retention.c
    src/solar_calculator.c
    src/sd_resilient.c
    src/sd_fault_inject.c
    src/wildsonic_trace.c
    src/retained_reboot.c
    src/fatal_handler.c
    src/system_assert.c
    src/watchdog.c
  )
  target_compile_definitions(app PRIVATE
    WILDSONIC_GIT_COMMIT=\"${WILDSONIC_GIT_COMMIT}\"
    WILDSONIC_GIT_BRANCH=\"${WILDSONIC_GIT_BRANCH}\"
  )
  target_sources_ifdef(CONFIG_WILDSONIC_BENCHMARKS app PRIVATE src/psram_benchmark.c)
  target_sources_ifdef(CONFIG_WILDSONIC_BENCHMARKS app PRIVATE src/sd_benchmark.c)
  zephyr_include_directories(src)
endif()
