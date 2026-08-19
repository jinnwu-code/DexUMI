# STM32 / Nucleo Bring-Up Files

This folder has two different things:

1. `prebuilt_hex/DexUMI_Inspire_STOCK_REQUIRES_TWO_ADS1256.hex`
   - This is the official DexUMI Inspire firmware copied from the open-source repo.
   - You can open this directly in STM32CubeProgrammer.
   - Important: stock DexUMI Inspire firmware expects two ADS1256 ADC boards. Your current setup has one ADS1256, so do not use this as the first functional test.

2. `uart_hello_source/main_uart_hello_snippet.c`
   - This is a simple UART transmit test source snippet.
   - STM32CubeProgrammer cannot open or compile `.c` files.
   - Use STM32CubeIDE to create/build the project, then flash the generated `.elf` or `.hex` with CubeProgrammer if you want.

Current Nucleo status:

1. `NUCLEO-F042K6` project was generated in:
   `C:\Users\puyan\STM32CubeIDE\workspace_2.2.0\nucleo_uart_test`
2. The UART + LED test firmware builds successfully.
3. The generated HEX is:
   `C:\Users\puyan\STM32CubeIDE\workspace_2.2.0\nucleo_uart_test\Debug\nucleo_uart_test.hex`
4. The board appears as `STMicroelectronics STLink Virtual COM Port (COM7)`.
5. Confirmed output at `115200` baud:
   `STM32 UART test + LED blink`

Current ADS1256 diagnostic firmware:

1. The current `nucleo_uart_test` CubeIDE project has been updated from UART-only to one-ADS1256 SPI diagnostic firmware.
2. A copied burnable HEX is available at:
   `joint_encoder\stm32\prebuilt_hex\nucleo_f042k6_ads1256_spi_test.hex`
3. It uses:
   - `USART2` / COM7 at `115200` baud for text output.
   - `SPI1`: `PA5=SCK`, `PA6=MISO/DOUT`, `PA7=MOSI/DIN`.
   - `PA11` as ADS1256 CS.
   - `PB1` as the active ADS1256 DRDY after hardware continuity check.
   - `PB0` and `PB1` are both printed for diagnostics.
4. Expected serial text begins with:
   `ADS1256 SPI TEST on NUCLEO-F042K6`
5. Repeating output format:
   `DRDY_PB0=<0 or 1> DRDY_PB1=<0 or 1> ACTIVE=PB1 WAIT=<OK or TIMEOUT> STATUS=0x.. CH0_raw=...`

Useful commands:

```bat
joint_encoder\stm32\build_nucleo_uart_test.bat
```

```powershell
python joint_encoder\scripts\read_serial_text.py --port COM7 --baud 115200
```

Recommended next action:

1. Burn `nucleo_f042k6_ads1256_spi_test_drdy_pb1.hex`.
2. Confirm the ADS1256 responds with a plausible `STATUS` value instead of always `0x00` or `0xFF`.
3. Confirm `CH0_raw` changes when the known channel-0 voltage changes.
3. Do not flash the stock DexUMI Inspire HEX yet unless a second ADS1256 is installed or the firmware is modified for one ADC.
