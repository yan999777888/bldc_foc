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
/* CC4 距周期结束的计数，采样点 = ARR - DRV_SAMPLE_BACK。
 *
 * 周期 = 8400 个计数 = 50us（168MHz / 20kHz）。取值两侧都要留余量：
 *
 *   前：采样起点必须晚于 上桥关断点 + 死区。上桥在 t = duty x 50us 关断，死区 500ns。
 *       本工程三个模式的占空比上限是 速度 0.35 / 力矩 0.45 / 位置 0.50，
 *       所以最晚的关断点是 25.0us + 0.5us = 25.5us。
 *   后：三相转换窗末端必须早于周期边界（下周期 t=0 上桥重新开通）。
 *       ADCCLK = 21MHz，每相 28 周期采样 + 12.5 转换 = 40.5 周期 = 1.929us，
 *       三相共 5.786us —— 不是旧注释写的 5.19us（那个数少算了转换的 12.5 周期）。
 *       另外 ADC_StartFastScan() 写在 MOTOR_FastTick() 的最后，前面还有读快照、
 *       8 点滑动平均、Hall_Sample 的三次 GPIO 读，中断里还要花一点时间才写 SWSTART。
 *       这个开销没有实测，下面按 1~3us 估。
 *
 * 旧值 1000（t = 44.05us）的账：即使中断开销按 0 算，44.05 + 5.786 = 49.84us，
 * 距 50us 边界只剩 0.16us；中断里只要花 1us 以上，C 相就越过边界
 * （按 1~3us 估，越过 0.8~2.8us）。
 * 也就是 C 相（有时还有 B 相）采到的是下周期上桥刚开通的瞬间，那时该相低边采样
 * 电阻里没有电流。旧注释说的“后余量 +0.76us”是按 5.19us 算的，算错了，实际是负的。
 *
 * 新值 2500（t = 35.11us）：按同样的 1~3us 估，C 相在 41.9~43.9us 转换完，
 * 距周期边界还有 6.1~8.1us；距最晚关断点 25.5us 有 +10.6us。两侧都有余量。
 *
 * 副作用：CC4 同时也定 Hall_Sample() 的采样时刻。挪完之后，离最后一次开关边沿的
 * 稳定时间从 18.5us 缩到 9.6us（duty=0.50 时）。霍尔有连续 3 次一致才认（150us）
 * 的确认机制兜底，但改完必须重跑 4.2 确认速度环没被带坏。
 *
 * 代价：duty > 0.70 时（关断点 > 35us）采样点会落回上桥导通段。本工程三个模式的
 * 占空比上限是 0.35 / 0.45 / 0.50，都远低于 0.70。真要用到 0.70 以上，
 * 必须把这个值改回去，或者改用上桥采样。 */
#define DRV_SAMPLE_BACK        2500u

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

/* 采样时刻（ADC 触发的 CCR4）。
 *   counts = 0  -> 固定模式：ARR - DRV_SAMPLE_BACK（t = 35.1us，上电默认）
 *   counts > 0  -> 动态模式：高边关断后再等 counts 个计数（1 计数 = 5.95ns）
 * 动态模式让采样点始终贴着开关沿，不受占空比影响 —— 详见 .c 里的说明。 */
void     DRV_SetSampleGuard(uint16_t counts);
uint16_t DRV_GetSampleGuard(void);
void     DRV_UpdateSamplePoint(void);
float   DRV_GetDuty(void);

/* 六步换相：step = 0~5（开环用），hall = 3bit 霍尔原始值（闭环用） */
void    DRV_ApplyStep(uint8_t step);
void    DRV_ApplyHall(uint8_t hall_raw);
uint8_t DRV_GetStep(void);      /* 当前步号 0~5，诊断用 */

/* 方向：+1 正转，-1 反转
 * 反转不改霍尔到步号的映射，只在 apply_step 里把同一对导通相的高边/低边对调：
 * 电流方向反了，转矩正好反号，悬空相不变 —— 和正转完全对称。 */
void    DRV_SetDirection(int8_t dir);
int8_t  DRV_GetDirection(void);

/* 三相全部关断（悬空，惯性滑行） */
void    DRV_Coast(void);
/* 三相下桥全通（能耗制动） */
void    DRV_Brake(void);

/* 一上电就把 PWM 定时器跑起来但栅极全关，之后靠 CCER 开关 */
void    DRV_TimerStart(void);

#endif /* __BSP_DRV8353_H */
