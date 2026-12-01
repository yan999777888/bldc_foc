/**
  ******************************************************************************
  * @file    bsp_pinmap.h
  * @brief   探索者 STM32F407 + POWER_DRV8353HR_V1 引脚分配
  * @note    每个区块都写明"使用前提"和"为什么不选别的脚"，改接线前先读这一段。
  ******************************************************************************
  */

#ifndef __BSP_PINMAP_H
#define __BSP_PINMAP_H

#include "stm32f4xx_hal.h"

/* ==========================================================================
 * 1. 功率板 P2 接口（3.3V 逻辑，6xPWM 模式）
 * --------------------------------------------------------------------------
 *  INHA / INLA  ->  PE9  / PE8    TIM1_CH1 / CH1N
 *  INHB / INLB  ->  PE11 / PE10   TIM1_CH2 / CH2N
 *  INHC / INLC  ->  PE13 / PE12   TIM1_CH3 / CH3N
 *
 * 为什么是 PE 而不是 PA8/PA9/PA10 + PB13/14/15：
 *   六路互补 PWM 由 TIM1 的复用功能决定，全片只有两组引脚可选：
 *     方案A：PA8/PA9/PA10 + PB13/PB14/PB15
 *     方案B：PE8~PE13（本工程采用）
 *
 *   方案A 的代价（全部是板上已有电路，不是"备用脚"）：
 *     PA8  = DCMI_XCLK + HS0038 红外接收头输出，板上带 4.7k 上拉；
 *            红外头是开集输出，一旦拉低就会和 MCU 的推挽输出对打，
 *            板卡说明明确"不建议做普通 IO"，用它做 PWM 是硬伤。
 *     PA9/PA10  = USART1，经 P6 跳线帽接 CH340 -- 用掉就得拔跳线，
 *                 还得外接 USB-TTL 才能看串口。
 *     PB13/PB14 = WM8978 BCLK / W25Q128 片选，PB15 = LCD 背光。
 *
 *   方案B 的代价只有一个：PE8~PE13 同时是 FSMC 数据线 D5~D10
 *   （板载 IS62WV51216 SRAM 与 TFTLCD 共用）。本项目不用 SRAM、不插 LCD，
 *   且 DRV_Init() 里已经把两个片选（PG10/PG12）和 NOE/NWE 拉高，
 *   SRAM 处于未选中状态，数据线呈高阻，不会和 PWM 输出打架。
 *   => 换取：不用拔任何跳线帽、串口走板载 USB、SPI Flash 和 SD 卡全部保住。
 * ========================================================================== */
#define DRV_EN_PORT            GPIOG
#define DRV_EN_PIN             GPIO_PIN_6      /* NRF_CE，不插无线模块即可 */
#define DRV_FAULT_PORT         GPIOG
#define DRV_FAULT_PIN          GPIO_PIN_7      /* NRF_CS，不插无线模块即可 */

/* ==========================================================================
 * 2. 霍尔输入（EXTI 5/6/7，三条线号互不相同才能各自触发）
 * --------------------------------------------------------------------------
 *  HA=PB6(EXTI6)  HB=PB7(EXTI7)  HC=PE5(EXTI5)
 *  三个脚在板上都是"完全独立"，只并到 OLED/CAMERA 接口，不插该模块即无冲突。
 *  三条线号都在 5~9，共用 EXTI9_5_IRQHandler，一个中断服务函数搞定。
 *  （注意：EXTI 是按线号复用的，PC7 虽然独立但也是 EXTI7，不能和 PB7 同时用。）
 * ========================================================================== */
#define HALL_A_PORT            GPIOB
#define HALL_A_PIN             GPIO_PIN_6
#define HALL_B_PORT            GPIOB
#define HALL_B_PIN             GPIO_PIN_7
#define HALL_C_PORT            GPIOE
#define HALL_C_PIN             GPIO_PIN_5

#define HALL_GPIO_CLK_ENABLE()   do{ __HAL_RCC_GPIOB_CLK_ENABLE(); \
                                     __HAL_RCC_GPIOE_CLK_ENABLE(); }while(0)

/* ==========================================================================
 * 3. 模拟量输入（全部 ADC1，DMA 循环扫描）
 * --------------------------------------------------------------------------
 *  rank  信号       引脚   ADC1 通道   板上占用情况
 *   1    IOUTA      PA4    IN4         OLED/CAMERA 接口 DAC 脚，不插即独立
 *   2    IOUTB      PA6    IN6         OLED/CAMERA 接口 PCLK 脚，不插即独立
 *   3    IOUTC      PB0    IN8         TFTLCD 触摸 SCK，不插 LCD 即独立
 *   4    ADC_CBUS   PB1    IN9         TFTLCD 触摸 PEN，不插 LCD 即独立
 *   5    ADC_VBUS   PC3    IN13        WM8978 DACDAT（codec 的输入方向）
 *   6    ADC_NTC    PC1    IN11        LAN8720 MDC（PHY 的输入方向）
 *
 * 为什么第 5、6 路放在 PC3/PC1：
 *   PA0~PA7/PB0/PB1 里真正"完全独立"的 ADC 脚只有 6 个，其中 PA0 是 WK_UP 按键、
 *   PA5 要拔 P12 跳线帽（TPAD）。为了不按任何按键、不拔任何跳线，
 *   剩下两路只能用 PC1/PC3 -- 这两根都是 MCU 单向输出给外设的脚
 *   （MDC、DACDAT），外部芯片不会反驱，做 ADC 输入电气上安全；
 *   代价是不能同时用板载音频播放和以太网 MDC 功能。
 *   绝不能用的：PC2（WM8978 ADCDAT，codec 会驱动）、PC0（MPU6050 INT 会驱动）、
 *   PC4/PC5（LAN8720 RXD，PHY 会驱动）。
 *
 * 第 7 路 VREFINT（内部通道，不占引脚）：
 *   说明书 4.2 写明三路相电流放大器的参考电压是板上 VREF_3.3V（NCP51460），
 *   而本工程 ADC 的参考是 MCU 的 VDDA（探索者板上 AMS1117 的输出），两者不是同一个源。
 *   VREFINT 的出厂校准值是在 3.3V 供电下测的，用它反推真实 VDDA，
 *   比直接写死 3.3V 准 1~2%，换算电流时不至于整体偏。
 * ========================================================================== */
#define ADC_IOUTA_PORT         GPIOA
#define ADC_IOUTA_PIN          GPIO_PIN_4
#define ADC_IOUTB_PORT         GPIOA
#define ADC_IOUTB_PIN          GPIO_PIN_6
#define ADC_IOUTC_PORT         GPIOB
#define ADC_IOUTC_PIN          GPIO_PIN_0
#define ADC_CBUS_PORT          GPIOB
#define ADC_CBUS_PIN           GPIO_PIN_1
#define ADC_VBUS_PORT          GPIOC
#define ADC_VBUS_PIN           GPIO_PIN_3
#define ADC_NTC_PORT           GPIOC
#define ADC_NTC_PIN            GPIO_PIN_1

#define ADC1_CH_IOUTA          ADC_CHANNEL_4
#define ADC1_CH_IOUTB          ADC_CHANNEL_6
#define ADC1_CH_IOUTC          ADC_CHANNEL_8
#define ADC1_CH_CBUS           ADC_CHANNEL_9
#define ADC1_CH_VBUS           ADC_CHANNEL_13
#define ADC1_CH_NTC            ADC_CHANNEL_11

/* 数组下标，必须和 rank 顺序一一对应 */
#define ADC_IDX_IOUTA          0
#define ADC_IDX_IOUTB          1
#define ADC_IDX_IOUTC          2
#define ADC_IDX_CBUS           3
#define ADC_IDX_VBUS           4
#define ADC_IDX_NTC            5
#define ADC_IDX_VREF           6       /* 内部 VREFINT，用来反推真实 VDDA */
#define ADC_CH_NUM             7

/* ==========================================================================
 * 4. 调试串口 USART3：PB10=TX / PB11=RX，配外接 USB-TTL 模块
 *    P10 跳线打到 ATK-MODULE 侧（出厂默认），USB-TTL 的 RXD 接 ATK-MODULE 的 TXD、
 *    TXD 接 RXD 即可；若直接飞线到排针，先拔掉 P10，PB10/PB11 变成完全独立。
 *
 *    为什么不用 USART1(PA9/PA10)：这两个脚在板上经 P6 并到 CH340 的 TXD 上，
 *    再挂一个 USB-TTL 就是两个输出顶同一个网络，所以调试口固定在 USART3。
 * ========================================================================== */
#define DBG_UART               USART3
#define DBG_UART_IRQn          USART3_IRQn
#define DBG_UART_CLK_ENABLE()  __HAL_RCC_USART3_CLK_ENABLE()

/* ==========================================================================
 * 5. 板上按键与 LED，直接用于起停和状态指示
 *    KEY0=PE4  KEY1=PE3  KEY2=PE2  按下为低
 *    DS0 =PF9 红灯   DS1 =PF10 绿灯
 * ========================================================================== */
#define KEY0_PORT              GPIOE
#define KEY0_PIN               GPIO_PIN_4
#define KEY1_PORT              GPIOE
#define KEY1_PIN               GPIO_PIN_3
#define KEY2_PORT              GPIOE
#define KEY2_PIN               GPIO_PIN_2

#define LED_R_PORT             GPIOF
#define LED_R_PIN              GPIO_PIN_9
#define LED_G_PORT             GPIOF
#define LED_G_PIN              GPIO_PIN_10

#define KEY_LED_GPIO_CLK_ENABLE() do{ __HAL_RCC_GPIOE_CLK_ENABLE(); \
                                      __HAL_RCC_GPIOF_CLK_ENABLE(); }while(0)

#endif /* __BSP_PINMAP_H */
