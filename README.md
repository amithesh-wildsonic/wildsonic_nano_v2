# WildSonic STM32WB55CG port

This is the standalone workspace for WildSonic on the uByte module with STM32WB55CG. The STM32L4 project remains in its own repository/workspace.

## Open in VS Code / Workbench for Zephyr

Open `wildsonic_stm32wb55.code-workspace`. Its settings point Workbench to the existing Zephyr west workspace at `/home/amithesh/workspaces/zephyrproject-4.5.0-rc2` and define a `WB55_PORTING` build profile. The Zephyr checkout is shared source/tooling; it is not copied into this project or this Git repository.

The project now defines a local `ubyte_stm32wb55cg` Zephyr board for the documented Ubyte STM32WB55CGU6 evaluation board. It uses the CG package pinctrl, USART1 on PA9/PA10, the board's 32 MHz HSE and 32.768 kHz LSE, and PA1 user LED. ADC input is provisionally PA0/ADC1_IN5 based on the board pinout. Verify these against your board revision before attaching peripherals or flashing. The board definition uses Zephyr's WB55CG SoC memory map (876 KiB visible to the M4, with wireless firmware memory reserved by the SoC definition). The Ubyte board documentation lists STM32WB55CGU6 as 1 MB flash and 256 KB SRAM; that differs from the earlier rough 512 KB/128 KB estimate.

## Current status

A console-only `WB55_BOOTSTRAP` profile is now available to validate the board, serial console, and Zephyr toolchain before enabling recorder hardware. Workbench selects this profile. The first CMake configure reached Kconfig/devicetree successfully after including the required CMSIS and STM32 HAL modules. The compile currently stops because the active Python environment is missing Zephyr's `pyelftools` dependency; install the Zephyr Python requirements in the interpreter used by Workbench, then rebuild.

This is still not a flash-ready recorder port. Audio capture, overlays, SD setup, and BLE module code still require WB55-specific work. Do not flash the `WB55_PORTING` profile yet. First install the missing Zephyr Python requirements and verify the bootstrap build, then port audio capture and SPI microSD support.

The device password has no compiled-in default; configure it with the console's password command before relying on password-protected services.

## Sleep power behavior

During scheduled STOP2 sleep, USB CDC and HSI48 are disabled and restored on wake. BLE advertising is not suspended, and the current board description has no SD-card power-switch GPIO, so both can still contribute to idle current.

Hardware reference: [Ubyte STM32WB55CGU6 evaluation board documentation](https://robu-prod-media.s3.ap-south-1.amazonaws.com/uploads/2025/04/STM32WB55CGU6-Evaluation-Board-Datasheet.pdf). See [PORTING.md](PORTING.md) for the port plan and remaining board-specific checks.
