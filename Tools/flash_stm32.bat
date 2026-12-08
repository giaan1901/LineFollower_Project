@echo off
setlocal
set "ROOT=%~dp0.."
set "ELF=%ROOT%\Debug\LineFollower_Project.elf"
set "PROG=E:\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe"

if not exist "%ELF%" (
    echo [ERROR] Khong tim thay file firmware: %ELF%
    pause
    exit /b 1
)

if not exist "%PROG%" (
    where STM32_Programmer_CLI.exe >nul 2>&1
    if errorlevel 1 (
        echo [ERROR] Khong tim thay STM32_Programmer_CLI.exe
        pause
        exit /b 1
    )
    set "PROG=STM32_Programmer_CLI.exe"
)

echo Dang kiem tra ST-LINK va nap %ELF% ...
"%PROG%" -c port=SWD mode=UR -w "%ELF%" -v -rst
if errorlevel 1 (
    echo.
    echo [LOI] Nap that bai. Kiem tra lai:
    echo   - Day SWDIO (PA13), SWCLK (PA14), GND, 3V3
    echo   - Dong cac phien debug khac (CubeIDE / VS Code)
    echo   - Rut cap USB cua BlackPill (PA11 dung chung LIN1)
    pause
    exit /b 1
)

echo.
echo [OK] Da nap firmware thanh cong vao STM32F411!
pause
