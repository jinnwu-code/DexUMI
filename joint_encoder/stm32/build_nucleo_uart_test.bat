@echo off
setlocal

rem Rebuild the STM32CubeIDE Nucleo UART test project and regenerate a HEX file.
rem Usage:
rem   build_nucleo_uart_test.bat
rem   build_nucleo_uart_test.bat clean

set "PROJECT_DIR=C:\Users\puyan\STM32CubeIDE\workspace_2.2.0\nucleo_uart_test"
set "BUILD_DIR=%PROJECT_DIR%\Debug"
set "CUBEIDE_DIR=C:\ST\STM32CubeIDE_2.2.0\STM32CubeIDE"
set "MAKE_DIR=%CUBEIDE_DIR%\plugins\com.st.stm32cube.ide.mcu.externaltools.make.win32_2.2.200.202604021615\tools\bin"
set "GNU_TOOLS_DIR=%CUBEIDE_DIR%\plugins\com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.14.3.rel1.win32_1.0.100.202602081740\tools\bin"

set "PATH=%GNU_TOOLS_DIR%;%MAKE_DIR%;%PATH%"

if not exist "%BUILD_DIR%\makefile" (
  echo ERROR: Could not find build makefile:
  echo   "%BUILD_DIR%\makefile"
  echo Open/generate the project from STM32CubeMX or STM32CubeIDE first.
  exit /b 1
)

pushd "%BUILD_DIR%" || exit /b 1

if /i "%~1"=="clean" (
  echo Cleaning %PROJECT_DIR%...
  make clean
  if errorlevel 1 goto :fail
)

echo Building %PROJECT_DIR%...
make all
if errorlevel 1 goto :fail

echo Generating HEX...
arm-none-eabi-objcopy -O ihex nucleo_uart_test.elf nucleo_uart_test.hex
if errorlevel 1 goto :fail

echo.
echo Build complete.
echo HEX:
echo   %BUILD_DIR%\nucleo_uart_test.hex
echo ELF:
echo   %BUILD_DIR%\nucleo_uart_test.elf

popd
exit /b 0

:fail
echo.
echo Build failed.
popd
exit /b 1

