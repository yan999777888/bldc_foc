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
/* 机械转速 rpm = 60e6 / (cycle_us x 极对数)，
 * cycle_us = 最近 6 个边沿间隔之和（一个完整电周期），
 * 用整电周期而不是单边沿，是为了抵消霍尔贴装误差和转子偏心带来的
 * 每转 6 次的系统性纹波。攒不够 6 个间隔时退回单边沿估计。 */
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

/* 转速读数是否可信：6 边沿窗口攒满、确认过有效跳变、且没有停转。
 * 起转头 6 个边沿（150rpm 时约 100ms）内返回 0 —— 这段时间
 * Hall_GetSpeedRpm 走的是单边沿回退，读数偏大且滞后，
 * 速度环不能用它来积分。 */
uint8_t            Hall_SpeedReady(void);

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
    uint32_t cycle_us;       /* 最近 6 个边沿间隔之和（一个电周期），转速实际用它 */
    uint8_t  cycle_fill;     /* 6 边沿累加器已经攒了几个间隔（<6 时退回单边沿估计） */
    uint32_t since_edge_ms;  /* 距上一次被接受的边沿多少毫秒 */
    uint32_t dt[6];          /* 最近 6 个被接受的边沿间隔(us)：转速窗口就是这 6 个间隔的和 */
    uint32_t since_us;       /* 距上一个被接受的边沿多少微秒 */
    float    rpm;            /* Hall_GetSpeedRpm() 的实际返回值 */
    /* ---- 六扇区宽度标定 ---- */
    uint8_t  sector_cal;     /* 1 = 已标定 */
    uint8_t  sector_cnt;     /* 已攒够样本的步数 0~6，用来判断还要转多久 */
    float    sector_w[6];    /* 归一化宽度（未标定时全 1.0） */
    float    sector_start[6];/* 各步起点电角度（未标定时 k*60） */
} hall_diag_t;

void               Hall_GetDiag(hall_diag_t *out);

/* 角度估计（只用于诊断打印，暂不参与控制）。
 * 霍尔只有 6 个电角度状态，位置只能在边沿处更新，分辨率 15 度机械角。
 * 边沿之间按“上一个边沿的间隔预测值”外推，可以得到带小数的位置。
 *
 * 两个必须知道的限制：
 *   1) 转子一停 since 会一直增长，外推分数会跑到 1，那时读数会凭空多出
 *      1 个 count。所以 since >= 预测间隔时直接判 valid=0，退回整数 count。
 *   2) 减速过程中预测间隔偏大，外推会偏乐观。err_deg / err_max_deg 就是
 *      用来量化这个偏差的：每个边沿到来时，实际间隔和预测间隔差多少。 */
typedef struct {
    int32_t  count;         /* 整数 count（霍尔边沿计数） */
    float    pos_f;         /* 位置估计（count，带小数）；valid=0 时等于 count */
    float    frac_deg;      /* 本扇区已走过的电角度；未标定时 0~60，标定后 0~60xw[step] */
    float    err_deg;       /* 最近一次边沿处外推的偏差（电角度）；未统计时为 0 */
    float    err_max_deg;   /* 运行以来 |err_deg| 的最大值 */
    uint8_t  valid;         /* 1 = 外推有效（since 在 1.6 倍预测时长以内且方向已知） */
    /* ---- 以下为 2026-12-09 新增：六扇区宽度标定 ---- */
    float    elec_deg;      /* 绝对电角度 0~360 = 扇区起点 + 扇区内实际角度。
                             * 未标定时退化为 step*60 + frac*60，与旧口径一致。
                             * FOC 的 Park 变换要用这个，不要再用 pos_f*60
                             * —— pos_f 的每个 count 被当成 60 度，而实际扇区
                             * 宽度是 45~78 度，直接用会带 11 度系统误差
                             * （本机实测，见 host/hall_est_sim.py）。 */
    uint8_t  sector_cal;    /* 1 = 六扇区宽度已标定；0 = 仍按等宽（各 60 度） */
    float    sector_w[6];   /* 归一化扇区宽度，和 = 6.0；未标定时全 1.0 */
} hall_est_t;

void               Hall_GetEst(hall_est_t *out);

/* 清掉六扇区宽度标定，回到"六等宽"的保守状态（Hall_Init 会自动调一次）。
 * 换电机、重新贴霍尔片之后要调，否则角度会带着旧的宽度表跑。 */
void               Hall_ResetSectorCal(void);

/* 每次霍尔跳变后回调（弱函数，默认空实现，在 main.c 里接管换相） */
void               Hall_OnEdge(uint8_t raw);

#endif /* __BSP_HALL_H */
