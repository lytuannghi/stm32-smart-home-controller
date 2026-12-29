@echo off
setlocal

set "TOOLCHAIN_BIN=C:\ST\STM32CubeIDE_2.3.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.14.3.rel1.win32_1.0.100.202602081740\tools\bin"
set "CC=%TOOLCHAIN_BIN%\arm-none-eabi-gcc.exe"
set "OBJCOPY=%TOOLCHAIN_BIN%\arm-none-eabi-objcopy.exe"
set "OBJDUMP=%TOOLCHAIN_BIN%\arm-none-eabi-objdump.exe"
set "SIZE=%TOOLCHAIN_BIN%\arm-none-eabi-size.exe"

set "PROJ_DIR=%~dp0"
set "OUT_DIR=%PROJ_DIR%build"
if not exist "%OUT_DIR%" mkdir "%OUT_DIR%"

"%CC%" -mcpu=cortex-m3 -mthumb -Os -g3 -Wall -Wextra -Werror ^
  -ffreestanding -fno-builtin -ffunction-sections -fdata-sections -nostdlib ^
  -T "%PROJ_DIR%stm32f103c8t6.ld" ^
  -Wl,--gc-sections -Wl,-Map="%OUT_DIR%\Asteroid_SmartHome_Final.map" ^
  "%PROJ_DIR%src\main.c" -lgcc -o "%OUT_DIR%\Asteroid_SmartHome_Final.elf"
if errorlevel 1 exit /b 1

"%OBJCOPY%" -O ihex "%OUT_DIR%\Asteroid_SmartHome_Final.elf" "%OUT_DIR%\Asteroid_SmartHome_Final.hex"
if errorlevel 1 exit /b 1

"%OBJCOPY%" -O binary "%OUT_DIR%\Asteroid_SmartHome_Final.elf" "%OUT_DIR%\Asteroid_SmartHome_Final.bin"
if errorlevel 1 exit /b 1

"%OBJDUMP%" -h -S "%OUT_DIR%\Asteroid_SmartHome_Final.elf" > "%OUT_DIR%\Asteroid_SmartHome_Final.lst"
if errorlevel 1 exit /b 1

"%SIZE%" "%OUT_DIR%\Asteroid_SmartHome_Final.elf"
if errorlevel 1 exit /b 1

echo BUILD SUCCESS: "%OUT_DIR%\Asteroid_SmartHome_Final.elf", ".hex" and ".bin"
endlocal
