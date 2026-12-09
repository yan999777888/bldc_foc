/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32f4xx_it.c
  * @brief   Interrupt Service Routines.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "stm32f4xx_it.h"
#include "bsp_hall.h"
#include "bsp_uart.h"
#include "bsp_ctrl.h"
#include <stdio.h>
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */

/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/* External variables --------------------------------------------------------*/

/* USER CODE BEGIN EV */

/* USER CODE END EV */

/******************************************************************************/
/*           Cortex-M4 Processor Interruption and Exception Handlers          */
/******************************************************************************/
/**
  * @brief This function handles Non maskable interrupt.
  */
void NMI_Handler(void)
{
  /* USER CODE BEGIN NonMaskableInt_IRQn 0 */

  /* USER CODE END NonMaskableInt_IRQn 0 */
  /* USER CODE BEGIN NonMaskableInt_IRQn 1 */
   while (1)
  {
  }
  /* USER CODE END NonMaskableInt_IRQn 1 */
}

/**
  * @brief This function handles Hard fault interrupt.
  */
void HardFault_Handler(void)
{
  /* USER CODE BEGIN HardFault_IRQn 0 */
  {
    /* 原来这里是空的 while(1)：一旦硬件异常，串口一个字都不出，
     * 现场表现就是"程序没跑起来"。这里把故障现场直接打出来。
     *
     * 不用 printf：异常时堆栈/重入状态都不可信，printf 的参数展开
     * （35 个变参以上要走栈）可能再触发一次故障。这里 snprintf 到
     * 固定缓冲，再用 50ms 短超时直发，发不出去就算了。
     *
     * 取栈帧：本工程没有 RTOS、也没有任何地方用 PSP，所以线程态和中断态
     * 的异常栈帧一律在 MSP 上，直接取 MSP 即可，不必解析 EXC_RETURN
     * （AC5 的 CMSIS 里没有 __get_LR 的声明）。
     * 栈帧顺序固定为 R0,R1,R2,R3,R12,LR,PC,xPSR。
     * 带 FPU 的扩展帧额外压 S0~S15/FPSCR 在更高地址，不影响前 8 个字。 */
    uint32_t msp = __get_MSP();
    uint32_t *f  = (uint32_t *)msp;
    char     buf[260];
    int      n;

    n = snprintf(buf, sizeof(buf),
        "\r\n[HARDFAULT] PC=%08lX LR=%08lX xPSR=%08lX\r\n"
        "  CFSR=%08lX HFSR=%08lX\r\n"
        "  MMFAR=%08lX BFAR=%08lX\r\n"
        "  R0=%08lX R1=%08lX R2=%08lX R3=%08lX R12=%08lX\r\n"
        "  sp=%08lX\r\n"
        "  判读: CFSR bit0-7=IACCVIOL/PRECISERR 等; bit25=DIVBYZERO; "
        "HFSR bit30=FORCED(由上面某项触发)\r\n",
        (unsigned long)f[6], (unsigned long)f[5], (unsigned long)f[7],
        (unsigned long)SCB->CFSR, (unsigned long)SCB->HFSR,
        (unsigned long)SCB->MMFAR, (unsigned long)SCB->BFAR,
        (unsigned long)f[0], (unsigned long)f[1], (unsigned long)f[2],
        (unsigned long)f[3], (unsigned long)f[4],
        (unsigned long)msp);

    if (n > 0 && n < (int)sizeof(buf)) {
        HAL_UART_Transmit(&huart_dbg, (uint8_t *)buf, (uint16_t)n, 50u);
    }
    __DSB();
  }
  /* 故障后必须停住：继续跑下去只会把功率级带进不确定状态 */
  while (1)
  {
    /* USER CODE BEGIN W1_HardFault_IRQn 0 */
    /* USER CODE END W1_HardFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Memory management fault.
  */
void MemManage_Handler(void)
{
  /* USER CODE BEGIN MemoryManagement_IRQn 0 */

  /* USER CODE END MemoryManagement_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_MemoryManagement_IRQn 0 */
    /* USER CODE END W1_MemoryManagement_IRQn 0 */
  }
}

/**
  * @brief This function handles Pre-fetch fault, memory access fault.
  */
void BusFault_Handler(void)
{
  /* USER CODE BEGIN BusFault_IRQn 0 */

  /* USER CODE END BusFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_BusFault_IRQn 0 */
    /* USER CODE END W1_BusFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Undefined instruction or illegal state.
  */
void UsageFault_Handler(void)
{
  /* USER CODE BEGIN UsageFault_IRQn 0 */

  /* USER CODE END UsageFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_UsageFault_IRQn 0 */
    /* USER CODE END W1_UsageFault_IRQn 0 */
  }
}

/**
  * @brief This function handles System service call via SWI instruction.
  */
void SVC_Handler(void)
{
  /* USER CODE BEGIN SVCall_IRQn 0 */

  /* USER CODE END SVCall_IRQn 0 */
  /* USER CODE BEGIN SVCall_IRQn 1 */

  /* USER CODE END SVCall_IRQn 1 */
}

/**
  * @brief This function handles Debug monitor.
  */
void DebugMon_Handler(void)
{
  /* USER CODE BEGIN DebugMonitor_IRQn 0 */

  /* USER CODE END DebugMonitor_IRQn 0 */
  /* USER CODE BEGIN DebugMonitor_IRQn 1 */

  /* USER CODE END DebugMonitor_IRQn 1 */
}

/**
  * @brief This function handles Pendable request for system service.
  */
void PendSV_Handler(void)
{
  /* USER CODE BEGIN PendSV_IRQn 0 */

  /* USER CODE END PendSV_IRQn 0 */
  /* USER CODE BEGIN PendSV_IRQn 1 */

  /* USER CODE END PendSV_IRQn 1 */
}

/**
  * @brief This function handles System tick timer.
  */
void SysTick_Handler(void)
{
  /* USER CODE BEGIN SysTick_IRQn 0 */

  /* USER CODE END SysTick_IRQn 0 */
  HAL_IncTick();
  /* USER CODE BEGIN SysTick_IRQn 1 */

  /* USER CODE END SysTick_IRQn 1 */
}

/******************************************************************************/
/* STM32F4xx Peripheral Interrupt Handlers                                    */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                      */
/* please refer to the startup file (startup_stm32f4xx.s).                    */
/******************************************************************************/

/* USER CODE BEGIN 1 */

/**
  * @brief  TIM1 捕获/比较中断：CC4 定为 PWM 周期末的采样时刻
  * @note   两件事都由这个事件触发：
  *           1) 硬件触发 ADC1 采三相电流（ADC 配置见 bsp_adc.c）
  *           2) 进本中断跑霍尔状态机 + 20kHz 电流环（MOTOR_FastTick）
  *         霍尔不用 EXTI 的原因：PWM 的 20kHz 开关噪声会把边沿中断打爆
  *         （实测每秒 2 万个假边沿），改成固定时刻采样就干净了。
  */
void TIM1_CC_IRQHandler(void)
{
  if (TIM1->SR & TIM_SR_CC4IF) {
    TIM1->SR = ~TIM_SR_CC4IF;
    MOTOR_FastTick();
  }
}

/**
  * @brief  USART3 全局中断：接收命令用
  */
void USART3_IRQHandler(void)
{
  HAL_UART_IRQHandler(&huart_dbg);
}

/* USER CODE END 1 */
