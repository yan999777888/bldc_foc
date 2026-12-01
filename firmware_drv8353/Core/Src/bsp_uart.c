/**
  ******************************************************************************
  * @file    bsp_uart.c
  * @brief   调试串口 + printf 重定向
  * @note    USART1(PA9/PA10) 经板上 P6 跳线帽直连 CH340，一根 USB 线即可。
  *          printf 是阻塞发送，115200 下一行 100 字符约 9ms，
  *          只适合 1Hz 级别的打印，不要放进高速控制环里。
  ******************************************************************************
  */

#include "main.h"
#include "bsp_uart.h"
#include <stdio.h>
#include <string.h>

UART_HandleTypeDef huart_dbg;

void UART_Init(void)
{
    huart_dbg.Instance          = DBG_UART;
    huart_dbg.Init.BaudRate     = 115200;
    huart_dbg.Init.WordLength   = UART_WORDLENGTH_8B;
    huart_dbg.Init.StopBits     = UART_STOPBITS_1;
    huart_dbg.Init.Parity       = UART_PARITY_NONE;
    huart_dbg.Init.Mode         = UART_MODE_TX_RX;
    huart_dbg.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart_dbg.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart_dbg) != HAL_OK) {
        Error_Handler();
    }
}

void UART_SendString(const char *s)
{
    HAL_UART_Transmit(&huart_dbg, (uint8_t *)s, (uint16_t)strlen(s), 1000);
}

void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
    if (huart->Instance != DBG_UART) {
        return;
    }

    GPIO_InitTypeDef gpio = {0};
    DBG_UART_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    /* USART1: PA9=TX, PA10=RX, AF7 */
    gpio.Pin       = GPIO_PIN_9 | GPIO_PIN_10;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_PULLUP;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &gpio);
}

/* printf 重定向到 USART1（配合 Keil 的 Use MicroLIB） */
int fputc(int ch, FILE *f)
{
    (void)f;
    uint8_t c = (uint8_t)ch;
    HAL_UART_Transmit(&huart_dbg, &c, 1, 100);
    return ch;
}
