/**
  ******************************************************************************
  * @file    bsp_uart.h
  * @brief   调试串口 USART3（PB10=TX / PB11=RX，115200，接外部 USB-TTL）
  ******************************************************************************
  */

#ifndef __BSP_UART_H
#define __BSP_UART_H

#include "bsp_pinmap.h"

extern UART_HandleTypeDef huart_dbg;

void UART_Init(void);
/* 直接发一段字节，不经过 printf */
void UART_SendString(const char *s);

/* 取一整行命令（\r 或 \n 结尾）。收到返回 1，否则 0。 */
int UART_ReadLine(char *out, uint8_t maxlen);

#endif /* __BSP_UART_H */
