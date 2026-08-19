# How To Use The UART Hello Snippet

1. Open STM32CubeIDE.
2. Create a new STM32 project for your exact Nucleo board.
3. Enable the USART connected to the ST-LINK virtual COM port.
   - Usually this is `USART2` on many Nucleo boards.
   - Baud rate: `115200`
   - Data: `8 bits`
   - Parity: `None`
   - Stop bits: `1`
4. Generate code.
5. Open `Core/Src/main.c`.
6. Add this near the top with the other includes:

```c
#include <string.h>
```

7. Inside `while (1)`, add:

```c
const char *msg = "STM32 UART test\r\n";
HAL_UART_Transmit(&huart2, (uint8_t *)msg, strlen(msg), 100);
HAL_Delay(500);
```

If your generated UART variable is `huart1`, use:

```c
HAL_UART_Transmit(&huart1, (uint8_t *)msg, strlen(msg), 100);
```

8. Build and flash from CubeIDE, or build and open the generated `.elf`/`.hex` in STM32CubeProgrammer.
9. Open the ST-LINK virtual COM port at `115200`.

Expected output:

```text
STM32 UART test
STM32 UART test
STM32 UART test
```

