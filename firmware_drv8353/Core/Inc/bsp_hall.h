/**
  ******************************************************************************
  * @file    bsp_hall.h
  * @brief   霍尔信号读取（EXTI 边沿中断）+ 转速/方向/位置估算
  ******************************************************************************
  */

#ifndef __BSP_HALL_H
#define __BSP_HALL_H

#include "bsp_pinmap.h"

typedef struct {
    uint8_t  raw;        /* 当前 3bit 霍尔值 (HA<<2)|(HB<<1)|HC */
    int8_t   step;       /* 对应换相步 0~5，-1 表示非法态 */
    int8_t   dir;        /* +1 正转，-1 反转，0 未定 */
    int32_t  count;      /* 电角度累计步数，每步 60 度电角度 */
    uint32_t edges;      /* 累计跳变次数 */
    uint32_t period_us;  /* 平滑后的跳变间隔（微秒） */
    uint32_t last_us;    /* 最近一次跳变的时间戳 */
    uint8_t  valid;      /* 至少收到过一次有效跳变 */
} hall_info_t;

void               Hall_Init(void);
void               Hall_GetCopy(hall_info_t *out);
uint8_t            Hall_ReadRaw(void);

/* 1ms 轮询兜底：EXTI 万一没触发，靠它也能更新状态并换相。
 * 与中断共用同一套状态机，电平没变时直接返回，不会重复计数。 */
void               Hall_PollUpdate(void);

/* 采样一次（由 TIM1 CC4 中断在 PWM 周期中点调用，20kHz）。
 * 连续 3 次一致才认，用来滤掉 PWM 耦合过来的尖峰。 */
void               Hall_Sample(void);

/* 电频率 = 1 / (6 x 跳变间隔) */
float              Hall_GetElecFreqHz(void);
/* 机械转速 rpm = 60e6 / (period_us x 6 x 极对数) */
float              Hall_GetSpeedRpm(uint8_t pole_pairs);
/* 电角度（0~360，按步数估算，不含步内插值） */
float              Hall_GetElecAngleDeg(void);

/* 清速度/周期状态，但保留位置计数（位置控制需要绝对位置） */
void               Hall_Reset(void);
/* 位置计数：每接受一个边沿 +/-1，机械角度 = count / (6 x 极对数) 圈 */
int32_t            Hall_GetCount(void);
int8_t             Hall_GetDir(void);
void               Hall_ZeroCount(void);
/* 超过 timeout_ms 没有跳变 -> 认为堵转/停转 */
uint8_t            Hall_IsStalled(uint32_t timeout_ms);

/* 诊断用：把测速链路上各个闸门的状态一次性取出来。
 * Hall_GetSpeedRpm() 返回 0 有三个互斥原因（period_us<150 / valid==0 /
 * 300ms 无边沿），只打 rpm=0 分不清是哪一个，这里全部暴露。 */
typedef struct {
    uint8_t  valid;          /* 是否确认过有效跳变 */
    uint8_t  stalled;        /* Hall_IsStalled(300) 的结果 */
    uint8_t  gate_period;    /* period_us < 150  -> 这一条就足以让 rpm=0 */
    uint8_t  gate_valid;     /* valid==0         -> 这一条就足以让 rpm=0 */
    uint8_t  gate_stall;     /* 300ms 无边沿     -> 这一条就足以让 rpm=0 */
    uint8_t  raw;            /* 当前霍尔 3bit */
    uint8_t  live;           /* 实时引脚电平（绕过状态机） */
    int8_t   step;
    int8_t   dir;
    int32_t  count;
    uint32_t edges;
    uint32_t period_us;
    uint32_t since_edge_ms;  /* 距上一次被接受的边沿多少毫秒 */
    float    rpm;            /* Hall_GetSpeedRpm() 的实际返回值 */
} hall_diag_t;

void               Hall_GetDiag(hall_diag_t *out);

/* 每次霍尔跳变后回调（弱函数，默认空实现，在 main.c 里接管换相） */
void               Hall_OnEdge(uint8_t raw);

#endif /* __BSP_HALL_H */
