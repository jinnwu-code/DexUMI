/*
 * STM32 Nucleo UART hello test snippet.
 *
 * Use this inside a STM32CubeIDE project generated for your exact Nucleo board.
 * Put the transmit loop inside main.c after MX_USARTx_UART_Init().
 *
 * Common Nucleo boards use huart2 for the onboard ST-LINK virtual COM port.
 * If CubeIDE generated huart1 instead, replace huart2 with huart1 below.
 */

#include "main.h"
#include <string.h>

extern UART_HandleTypeDef huart2;

void uart_hello_loop(void)
{
    const char *msg = "STM32 UART test\r\n";

    while (1)
    {
        HAL_UART_Transmit(&huart2, (uint8_t *)msg, strlen(msg), 100);
        HAL_Delay(500);
    }
}

