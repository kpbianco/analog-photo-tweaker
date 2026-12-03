# ACT firmware

For a NUCLEO-H753ZI with the ACT Effects board, adapter, and ILI9341 display/SD module wired as in the report. 

## Build

Install the complete Arm GNU `arm-none-eabi` toolchain (14.2.Rel1 was used originally) and GNU Make. Keep the repo path free of spaces. On Windows, use MSYS2 UCRT64 and install Make with `pacman -S --needed make`. Add the Arm toolchain's `bin` folder to the build shell's PATH.

```sh
make
```

The firmware is `build/firmware.hex`

## Flash

Install STM32CubeProgrammer and add its `bin` folder to PATH. On Windows, run this from PowerShell. With power off, disconnect the external boards, then connect the Nucleo's ST-LINK USB port. Use one board at a time.

```powershell
STM32_Programmer_CLI -c port=SWD -w build/firmware.hex -v -rst
```

 Install the ST-LINK driver if Windows does not detect the probe.

## Use

Reconnect the final wiring with power off.

Copy `assets/PHOTO.BMP` to the root of a FAT16/FAT32 microSD card.

