# AGENTS.md

STM32CubeMX-generated bare-metal firmware for STM32F411CEU6 (Cortex-M4, hard float, 512 KB flash / 128 KB RAM). C11, STM32 HAL, CMake + Ninja. No tests or CI in this repo.

## Build

The repo root is the parent of `build/`. Use the CMake presets from the repo root. `arm-none-eabi-gcc` on `PATH` must be the distro toolchain with newlib-nano (`/usr/bin/arm-none-eabi-gcc`); the Xilinx Vitis `arm-none-eabi-gcc` also on `PATH` is a wrapper without `libg_nano`/`libc_nano` and fails at link with `cannot find -lg_nano`.

```sh
PATH=/usr/bin:/bin cmake --preset Debug
PATH=/usr/bin:/bin cmake --build --preset Debug   # produces build/Debug/arm.elf
```

- Use the same `PATH=/usr/bin:/bin` prefix for both commands so `cmake`, `ninja`, and `arm-none-eabi-gcc` all resolve to the distro tools.
- Presets use Ninja and toolchain `cmake/gcc-arm-none-eabi.cmake`; output goes to `build/<presetName>/`.
- **Do not** run `cmake -B build` or reuse the existing root `build/` directory: `build/CMakeCache.txt` there was configured with the host compiler (`/bin/cc`, Unix Makefiles) and will not produce ARM firmware (its `compile_commands.json` is also host-based). Use a preset; `build/Debug/` and `build/Release/` are separate preset build dirs.
- `cmake/gcc-arm-none-eabi.cmake` hardcodes `-T ${CMAKE_SOURCE_DIR}/STM32F411XX_FLASH.ld` and the MCU flags; `CMakePresets.json` only defines Debug/Release.
- `CMAKE_EXPORT_COMPILE_COMMANDS` is on, so `build/Debug/compile_commands.json` is available for clangd/indexing.

## Debugging / flashing (OpenOCD + ST-Link)

- Probe on this machine: ST-Link/V2 (`0483:3748`) on SWD; `openocd.cfg` selects `interface/stlink.cfg`, `hla_swd`, `target/stm32f4x.cfg`.
- CLI flash: `openocd -f openocd.cfg -c "program build/Debug/arm.elf verify reset exit"`.
- Manual GDB: `openocd -f openocd.cfg` then `arm-none-eabi-gdb build/Debug/arm.elf`, `target extended-remote :3333`. Use `/usr/bin/arm-none-eabi-gdb` (gdb-multiarch), not the Xilinx one.
- VS Code (Cortex-Debug + CMake Tools extensions are installed): `.vscode/launch.json` has "Debug (OpenOCD + ST-Link)" (builds then runs to `main`) and "Attach"; `.vscode/tasks.json` has `build Debug` / `build Release` / `flash Debug (OpenOCD)`. All pin the `/usr/bin:/bin` PATH and `/usr/bin/arm-none-eabi-gdb`.

## Project layout and code generation

- `arm.ioc` + `.mxproject` are STM32CubeMX project files; `cmake/stm32cubemx/CMakeLists.txt` lists generated sources/includes/defines.
- `Core/Inc`, `Core/Src`, `Drivers/` and `startup_stm32f411xe.s` are CubeMX-managed. User code must stay inside `/* USER CODE BEGIN ... */` / `/* USER CODE END ... */` blocks in generated files, or it is lost on regeneration.
- Root `CMakeLists.txt` is generated only once and safe to edit: add extra sources, include paths, defines, and libraries to the `arm` target there.
- New peripheral/source files must also be added to `cmake/stm32cubemx/CMakeLists.txt` (or root `CMakeLists.txt` for hand-written code), since `MX_Application_Src` / `STM32_Drivers_Src` explicitly enumerate files.
- Generated files show `/* USER CODE BEGIN ... */`; `HAL_UART_MspInit` etc. live in `Core/Src/usart.c`, `tim.c`, `gpio.c`; `main.c` initializes GPIO, TIM1, USART1 and enters an empty `while(1)`.

## Hardware/config facts to know

- Pinout (from `arm.ioc`): TIM1 CH1–CH4 on PA8–PA11 (PA8/PA9 = CH1/2, PA10/PA11 = CH3/4); USART1 TX/RX on PA15/PB3 (remapped pins, async); SWD on PA13/PA14; LED/user GPIO PC13 output.
- Clock config in `main.c` currently runs from HSI directly (no PLL, 16 MHz), even though HSE/LSE pins are defined in CubeMX. Don't assume PLL frequency without checking `SystemClock_Config`.
- `Core/Src/syscalls.c` and `sysmem.c` provide newlib syscalls/heap for `nano.specs`; `printf` over UART is not wired up by default.
- C++ is enabled in toolchain file with `-fno-rtti -fno-exceptions -fno-threadsafe-statics`; project is C-only so far.
