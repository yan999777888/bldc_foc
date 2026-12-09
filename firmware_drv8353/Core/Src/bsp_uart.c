/**
  ******************************************************************************
  * @file    bsp_uart.c
  * @brief   调试串口 + printf 重定向
  * @note    USART3(PB10/PB11)，配外部 USB-TTL 模块使用：
  *          P10 跳线打到 ATK-MODULE 侧，USB-TTL 的 RXD 接 ATK-MODULE 的 TXD，
  *          TXD 接 RXD。飞线到排针的话先拔 P10。
  *          printf 是阻塞发送，115200 下一行 100 字符约 9ms，
  *          只适合 1Hz 级别的打印，不要放进高速控制环里。
  ******************************************************************************
  */

#include "main.h"
#include "bsp_uart.h"
#include <stdio.h>
#include <string.h>

UART_HandleTypeDef huart_dbg;

/* ---- 接收环形缓冲：上位机下发行指令（P/V/S/Z/?） ---- */
/* 128 字节（原 64）。115200 下 64 字节约 5.6ms 就满，而主循环里
 * task_report / 诊断行一次阻塞十几到二十几毫秒；一旦 ring 满，
 * 接收中断会直接丢字节（见下面"满了就丢"），命令就整条丢掉。
 * 2026-12-09 12:37 的 4.2 里 V450 没生效，怀疑就是这个。 */
#define UART_RX_SIZE   128
static volatile uint8_t s_rx_buf[UART_RX_SIZE];
static volatile uint8_t s_rx_head = 0;
static volatile uint8_t s_rx_tail = 0;
static uint8_t s_rx_byte;
static volatile uint32_t s_rx_last_ms;   /* 最后一个字节到达的时刻 */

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

    /* 打开接收中断，一个字节一个字节地收 */
    HAL_UART_Receive_IT(&huart_dbg, &s_rx_byte, 1);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != DBG_UART) {
        return;
    }
    uint8_t next = (uint8_t)((s_rx_head + 1u) % UART_RX_SIZE);
    if (next != s_rx_tail) {            /* 满了就丢，不覆盖未读数据 */
        s_rx_buf[s_rx_head] = s_rx_byte;
        s_rx_head = next;
        s_rx_last_ms = HAL_GetTick();
    }
    HAL_UART_Receive_IT(&huart_dbg, &s_rx_byte, 1);
}

/* 取一整行（以 \r 或 \n 结尾），收到返回 1，否则 0 */
int UART_ReadLine(char *out, uint8_t maxlen)
{
    static uint8_t n = 0;
    char c;

    if (maxlen < 2u) {
        return 0;
    }

    while (s_rx_tail != s_rx_head) {
        c = (char)s_rx_buf[s_rx_tail];
        s_rx_tail = (uint8_t)((s_rx_tail + 1u) % UART_RX_SIZE);

        if (c == '\r' || c == '\n') {
            if (n == 0u) {
                continue;
            }
            out[n] = '\0';
            n = 0u;
            return 1;
        }
        if (n < (uint8_t)(maxlen - 1u)) {
            out[n++] = c;
        }
    }

    /* 没有换行符也没关系：100ms 没再来字节就当一条命令结束。
     * 这样串口助手不勾"发送新行"也能用。 */
    if (n > 0u && (HAL_GetTick() - s_rx_last_ms) > 100u) {
        out[n] = '\0';
        n = 0u;
        return 1;
    }
    return 0;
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
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* USART3: PB10=TX, PB11=RX, AF7 */
    gpio.Pin       = GPIO_PIN_10 | GPIO_PIN_11;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_PULLUP;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF7_USART3;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* 接收中断必须打开 NVIC，否则 HAL_UART_Receive_IT 永远等不到字节 */
    HAL_NVIC_SetPriority(DBG_UART_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(DBG_UART_IRQn);
}

/* printf 重定向到 USART3（配合 Keil 的 Use MicroLIB） */
int fputc(int ch, FILE *f)
{
    (void)f;
    uint8_t c = (uint8_t)ch;
    HAL_UART_Transmit(&huart_dbg, &c, 1, 100);
    return ch;
}
