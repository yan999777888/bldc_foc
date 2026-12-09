/**
  ******************************************************************************
  * @file    bsp_adc.h
  * @brief   功率板模拟量采集（双 ADC：电流同步采样 + 慢量连续扫描）
  *
  * 为什么拆成两片 ADC：
  *   三相电流要做电流环，必须和 PWM 同步、每个周期都采；
  *   母线电压/母线电流/温度变化慢，采样时间长（NTC 要 480 周期），
  *   两者塞进同一个序列的话一轮要 160us 以上，根本跟不上 20kHz 的 PWM。
  *   所以：
  *     ADC1 = 三相电流 + VREFINT，由 TIM1_CC4 触发（每周期一次，约 18us）；
  *     ADC2 = 母线电流 / 母线电压 / NTC，连续扫描（约 30kHz 一轮）。
  *   VREFINT 必须放 ADC1：F407 的 VREFINT 只内部连到 ADC1_IN17，
  *   ADC2/ADC3 的通道 17 是悬空的，读出来是噪声。
  ******************************************************************************
  */

#ifndef __BSP_ADC_H
#define __BSP_ADC_H

#include "bsp_pinmap.h"

/* 快通道（ADC1 规则组）里的排列顺序，必须和 ADC_Init 的 rank 一致 */
#define ADC_CUR_IOUTA     0
#define ADC_CUR_IOUTB     1
#define ADC_CUR_IOUTC     2
#define ADC_CUR_VREF      3
#define ADC_CUR_NUM       4

/* 慢通道（ADC2 规则组）里的排列顺序 */
#define ADC_SLOW_CBUS     0
#define ADC_SLOW_VBUS     1
#define ADC_SLOW_NTC      2
#define ADC_SLOW_NUM      3

typedef struct {
    uint16_t raw[ADC_CH_NUM];   /* 下标仍按 bsp_pinmap.h 的 ADC_IDX_xxx */
    float    iout_a;        /* A，已扣零点，50ms 低通（显示/保护用） */
    float    iout_b;
    float    iout_c;
    float    ibus;          /* A，单向 */
    float    vbus;          /* V */
    float    temp_c;        /* 摄氏度 */
    uint8_t  offset_ok;     /* 零点是否已标定 */
} drv_sample_t;

void  ADC_Init(void);

/* 停机状态下调用：采 n 次求平均，作为三相电流零点（理论 VREF/2 ≈ 1.65V）。
 * 内部会丢弃三相原始码互相差太多的样本；有效样本不足一半时
 * 保持"未标定"状态，调用方应据此拒绝启动。 */
void  ADC_CalibrateOffset(uint16_t n);

/* 标定默认样本数。零点误差 = 噪声 σ / √N，这是标定唯一真正的精度指标。
 *
 * 原来 N=128、每 2ms 采一次：σ≈50 计数时零点误差约 4.4 计数 = 0.36A（5V/V 档）。
 * 这个误差每次 motor_start 都重新随机一遍，直接解释了“同一版固件两次真机结果
 * 逐状态对不上”——不是硬件变了，是零点每次都不一样。
 *
 * 改成 N=1024、每 1ms 采一次：误差降到约 1.6 计数 = 0.13A，标定耗时约 1 秒。
 * 1ms 间隔是 50us 采样周期的 20 倍，样本之间基本不相关，平均才有意义。
 * 换 20V/V 档后同样的 N 误差再降到约 0.03A。 */
#define ADC_CAL_DEFAULT_N   1024u

/* 已使能时放大器输出中点应为 VREF/2 ≈ 1.65V；
 * 偏离这个窗口说明放大器没建立或已损坏，不能带病运行。 */
#define ADC_MID_LO_V   1.40f
#define ADC_MID_HI_V   1.90f

/* 读最近一次标定的结果：三个零点电压、标定期间原始码峰峰值、是否可信 */
void  ADC_GetCalInfo(float *off_v, uint16_t *spread, uint8_t *plausible);

/* 标定期间的噪声统计：各相标准差（计数）与被判为贴轨的拍数 */
void  ADC_GetCalNoise(uint16_t *sigma, uint8_t *rail);

/* 原始码计数 -> 相电流（A），按当前板上增益档位换算 */
float ADC_CountsToAmp(uint16_t counts);

/* 取一份最新样本（含 50ms 低通，用于显示与慢速保护） */
void  ADC_GetSample(drv_sample_t *out);

/* 启动一次快通道（三相电流 + VREFINT）转换。
 * 必须在 TIM1_CC4 中断里、且在本周期数据读完之后调用。 */
void  ADC_StartFastScan(void);

/* 相电流滑动平均（ADC_IPH_AVG_N 点，20kHz 下 8 点 = 0.4ms）。
 * 供电流环 / 遥测 / 软件保护使用。
 *
 * 为什么要平均：实测本板在 5V/V 档噪声 sigma 约 5A（79.5mA/LSB）。
 * 而保护用的是 50ms 峰值保持，等于取 3000 个样本的最大值，
 * 纯噪声的期望峰值就有 20A，正好撞上 20A 的保护阈值 -> 必然误停机。
 * 8 点平均把 sigma 压到 1.77A，3000 样本期望峰值降到 7.1A，余量 2.8 倍。
 *
 * 返回 1 表示数据可用；返回 0 表示零点未标定，或三相之和明显不自洽
 * （说明读到了被本轮转换半覆盖的缓冲）。 */
uint8_t ADC_GetPhaseCurrents(float *ia, float *ib, float *ic);

/* 与上一次 ADC_GetPhaseCurrents() 同一份快照的瞬时值（未滤波）。
 * 不重新读 DMA 缓冲，所以和滤波值严格对应同一拍。
 * 只给中断级硬过流用：短路电流上升极快，0.4ms 的平均延迟不能接受。 */
void  ADC_GetPhaseRaw(float *ia, float *ib, float *ic);

/* 滑动平均点数。8 点 = 20kHz 下 0.4ms。
 * 再大虽然噪声更低，但会拖慢保护与电流环响应；8 是折中。 */
#define ADC_IPH_AVG_N   8u

/* 上报电流（遥测 / 串口打印 / 上位机 / 外部绘图工具）用的滑动平均点数。
 * 32 点 = 20kHz 下 1.6ms。
 *
 * 为什么单独一档：8 点（0.4ms）那一档是给电流环和软件保护用的，延迟不能大；
 * 而遥测原先直接取 8 点那一份的单点快照，外部绘图工具画出来的就是一条乱跳的线。
 *
 * 32 点把噪声再压约 2 倍；1.6ms 远短于一个霍尔状态（150rpm 时 16.7ms、
 * 300rpm 时 8.3ms），所以 3.2 的“按霍尔状态分组求均值”不会被抹平。
 * 想要更平滑可以调大，但超过约 3ms 就开始跨霍尔状态平均，3.2 会失真。 */
#define ADC_IPH_AVG_SLOW_N   32u

/* 取上报用相电流：最近 ADC_IPH_AVG_SLOW_N 个 20kHz 样本的滑动平均（1.6ms）。
 * 只给遥测/显示/上位机；电流环与保护请继续用 ADC_GetPhaseCurrents()。 */
void  ADC_GetPhaseCurrentsSlow(float *ia, float *ib, float *ic);

/* 力估计专用的相电流：256 点块平均 = 20kHz 下 12.8ms。
 *
 * 为什么不复用 32 点那一档：它被刻意限制在 1.6ms，是为了不跨霍尔状态
 * （3.2 要按状态分组）；而力/力矩估计要的是"跨很多状态的平均"，正好相反。
 *
 * 噪声：单点 sigma 约 44 计数，256 点 -> 2.8 计数 = 55mA。
 * 输出每 12.8ms 更新一次（约 78Hz），足够做抓持力。
 *
 * 注意：这一档**不随换相清零**，否则永远只有 1.6ms 的窗口，等于没用。
 *
 * 输出的是 **|i| 的平均**（不是带符号电流）。相电流是交流，带符号做长平均会
 * 趋近 0；六步换相任何时刻两相导通、大小相等方向相反，所以
 *   平均导通电流 = (ifa + ifb + ifc) / 2
 * 这个量与力矩成正比，才是抓持力估计要用的。 */
#define ADC_IPH_AVG_FORCE_N   256u
void  ADC_GetPhaseCurrentsForce(float *ia, float *ib, float *ic);

/* 母线电流零点手动微调，单位 A（正数 = 从读数里减掉这么多）。
 * 上电标定只能扣掉"桥臂没通电时"的零点；实际运行时 INA180 的偏置会随温度/
 * 共模漂几十毫安，实测偏了 0.13~0.15A（固件报 0.19A，电流表 0.06A）。
 * 用 O <mA> 命令对着电流表调一次，误差就归零。 */
void  ADC_SetBusTrim(float amps);
float ADC_GetBusTrim(void);
uint16_t ADC_GetForceFill(void);

/* 最近一次扣掉的共模分量 (a+b+c)/3，单位 A。诊断用：正常在 0 附近，
 * 稳定偏离 0 说明三路 CSA 零点整体漂移。 */
float ADC_GetCommonMode(void);

/* 换相时清空上报用的慢速滑动平均，避免 1.6ms 窗口跨霍尔状态。
 * 只在 20kHz 中断里调用。 */
void  ADC_ResetSlowAvg(void);

/* 只读原始码，供标定/诊断 */
void  ADC_GetRawCodes(uint16_t *cur, uint16_t *slow);

/* 实测 VDDA（由内部 VREFINT 反推），用来核对 ADC 参考电压是否偏离名义 3.3V */
float ADC_GetVdda(void);

#endif /* __BSP_ADC_H */
