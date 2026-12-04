/**
  ******************************************************************************
  * @file    bsp_drv8353.h
  * @brief   POWER_DRV8353HR_V1 功率板驱动（TIM1 六路互补 PWM + 六步换相）
  ******************************************************************************
  */

#ifndef __BSP_DRV8353_H
#define __BSP_DRV8353_H

#include "bsp_pinmap.h"

#define DRV_PWM_FREQ_HZ        20000u   /* 板子标称 10k~40k，取 20k */
#define DRV_DEAD_TIME_NS       500u     /* 6xPWM 模式死区由 MCU 自己插 */
#define DRV_DUTY_MAX           0.85f    /* 上限 85%：再高就没有低边采样窗口了 */
/* CC4 距周期结束的计数，采样点 = ARR-1000（周期 88.1% 处，t=44.05us）。
 *
 * 取值是算出来的，两侧都要留余量：
 *   前：采样起点必须晚于 上桥关断点 + 死区。duty=85% 时上桥在 t=42.50us 关断，
 *       加 500ns 死区 -> 43.00us，采样起点 44.05us，余量 +1.05us。
 *   后：三相采样窗末端必须早于周期边界（下周期 t=0 上桥重新开通）。
 *       ADCCLK=21MHz，三相各 28 周期采样 + 12.5 转换，窗末端 = 起点 + 5.19us。
 *
 * 原来取 700（t=45.83us）前侧余量有 +3.33us，但后侧是负的：
 * IOUTC 的采样窗 49.69~51.02us 跨过了 50us 边界，会采到下周期上桥开通的换相瞬态。
 * 700 -> 1000 后窗末端 49.24us，后余量 +0.76us。
 * 1100 也可用（+0.45/+1.36），但前侧余量偏薄，取 1000 更均衡。 */
#define DRV_SAMPLE_BACK        1000u

/* 三相编号 */
#define PH_A                   0u
#define PH_B                   1u
#define PH_C                   2u

void    DRV_Init(void);

/* 使能/失能：DRV_Disable() 会先关所有栅极再拉低 EN */
void    DRV_Enable(void);
void    DRV_Disable(void);
uint8_t DRV_IsEnabled(void);

/* FAULT 低电平有效，返回 1 表示当前有故障 */
uint8_t DRV_IsFault(void);

/* 设置当前步的占空比（0.0~1.0），运行中可随时调用 */
void    DRV_SetDuty(float duty);
float   DRV_GetDuty(void);

/* 六步换相：step = 0~5（开环用），hall = 3bit 霍尔原始值（闭环用） */
void    DRV_ApplyStep(uint8_t step);
void    DRV_ApplyHall(uint8_t hall_raw);
uint8_t DRV_GetStep(void);      /* 当前步号 0~5，诊断用 */

/* 方向：+1 正转，-1 反转。
 * 实现等价于"同时交换两根相线和两根霍尔线"，换相表不用改。 */
void    DRV_SetDirection(int8_t dir);
int8_t  DRV_GetDirection(void);

/* 三相全部关断（悬空，惯性滑行） */
void    DRV_Coast(void);
/* 三相下桥全通（能耗制动） */
void    DRV_Brake(void);

/* 一上电就把 PWM 定时器跑起来但栅极全关，之后靠 CCER 开关 */
void    DRV_TimerStart(void);

#endif /* __BSP_DRV8353_H */
