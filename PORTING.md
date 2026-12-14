# STM32WB55CG uByte port

This is an isolated working copy of the WildSonic application for evaluation on the uByte STM32WB55CG module. The original `app/` remains the STM32L476RG application.

## Initial target

The project now contains a local `ubyte_stm32wb55cg` Zephyr board definition based on the Ubyte STM32WB55CGU6 evaluation-board documentation. It sets the CG package pinctrl, USART1 console pins PA9/PA10, HSE/LSE clocks, and PA1 user LED. The ADC node uses PA0/ADC1_IN5 provisionally; confirm the board revision pinout before attaching the microphone or other peripherals.

## Port status

- Recorder, WAV, DSP, scheduling, and console sources are copied for reuse.
- The copied project still contains the L476-specific ADC/TIM6/DMA backend, L476-specific devicetree overlay and SD overlays. These must not be treated as WB55-ready.
- The copied external BLE-module code is still present and wired into the app build. It must be gated/removed for the WB55 evaluation before the firmware can omit it. WB55 native BLE is a later integration using the M0+ wireless core and compatible wireless firmware.
- First milestone: establish a board-specific minimal build/console, then port ADC capture, then SD recording. PSRAM and high-rate performance are later milestones.

Do not flash the recorder profile until capture, storage, and wireless-core firmware handling are validated on the Ubyte board.

## Workbench / west setup

Open `wildsonic_stm32wb55.code-workspace` in VS Code with the Workbench for Zephyr extension. The `WB55_PORTING` profile uses the existing west checkout at `/home/amithesh/workspaces/zephyrproject-4.5.0-rc2` and the local `ubyte_stm32wb55cg` board target. Install/register the Zephyr SDK in Workbench if it is not already registered. The shell used during setup did not have the `west` command available on `PATH`; activate the existing Zephyr environment/toolchain before invoking CLI builds.

The target/profile is scaffolding only. The current source still includes STM32L4-only hardware code and must not be flashed to the uByte module.


## Current first checkpoint

The `WB55_BOOTSTRAP` CMake option selects `configs/wb55_bootstrap.conf` and `src/wb55_bootstrap.c`, bypassing the copied L4 recorder sources and SD overlays. This is a console-only board/toolchain smoke profile. CMake configuration reaches devicetree and Kconfig when the CMSIS, CMSIS 6, and STM32 HAL modules are supplied. Compilation currently stops because the Python interpreter used by the build lacks `pyelftools`, a Zephyr build dependency. Install the Zephyr Python requirements in the Workbench-selected interpreter, then rebuild this profile.


## MCU memory note

The Ubyte board document identifies the fitted part as STM32WB55CGU6 and lists 1 MB flash / 256 KB SRAM. This corrects the earlier rough 512 KB / 128 KB estimate. The Zephyr STM32WB55 SoC DTS exposes 876 KiB to the M4 and reserves the remainder for the wireless core. Confirm the laser marking on the MCU if the module is a different density variant.
