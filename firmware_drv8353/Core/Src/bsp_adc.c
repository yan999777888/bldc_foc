/**
  ******************************************************************************
  * @file    bsp_adc.c
  * @brief   功率板模拟量：三相相电流 / 母线电流 / 母线电压 / NTC
  *
  * 换算系数（来自说明书第 4 章与原理图）：
  *   相电流  2mΩ x 5V/V   -> 10mV/A，零点 = VREF/2 ≈ 1.65V（驱动器使能后才成立）
  *   母线电流 2mΩ x 20V/V -> 40mV/A，单向，0A 对应 0V
  *   母线电压 124k/4.7k    -> 1/27.38，90V 对应满量程 3.3V
  *   NTC      10k 上拉 + 10k/B3950
  *
  * 关于参考电压（说明书 4.2）：放大器以板上 VREF_3.3V 为参考，
  * 而 MCU 的 ADC 以 VDDA 为参考。这里用内部 VREFINT 反推真实 VDDA，
  * 不用名义值 3.3V，避免整体比例误差。
  *
  * ---- 采样时序（本文件的核心）----
  *   改造前：ADC1 连续扫描 7 路，一轮 161us（6.2kHz），与 20kHz 的 PWM 完全异步，
  *          采样点相对开关边沿一直在漂，可能采到导通段也可能采到续流段，
  *          读数忽大忽小 -- 这种数据不能拿去做电流环。
  *   改造后：ADC1 由 TIM1_CC4 触发，每个 PWM 周期在"周期末"采一次。
  *          本工程 PWM 是边沿对齐、PWM1 模式，CNT > CCR 时下桥导通；
  *          CC4 设在 ARR-2500（t=35.11us），此刻下桥已全部打开，三个低边采样电阻
  *          同时有电流流过，是低边采样的正确时刻。取值推导见 bsp_drv8353.h。
  *          注意：这里的“周期末”必须留够三相转换的 5.786us 再加中断开销，
  *          否则 C 相会采到下周期上桥开通的瞬间。
  ******************************************************************************
  */

#include "main.h"
#include "bsp_adc.h"
#include <math.h>

ADC_HandleTypeDef  hadc1;           /* 快通道：三相电流 + VREFINT，TIM1_CC4 触发 */
DMA_HandleTypeDef  hdma_adc1;
ADC_HandleTypeDef  hadc2;           /* 慢通道：母线/温度，连续扫描 */
DMA_HandleTypeDef  hdma_adc2;

/* 快通道缓冲：每次 CC4 触发写一轮，循环覆盖 */
static uint16_t s_cur_raw[ADC_CUR_NUM];

/* ADC1 是否已配置好。TIM1 的 CC4 中断比 ADC_Init 早开始跑，
 * 没配好之前写 SWSTART 没意义，用一个标志挡掉。 */
static volatile uint8_t s_fast_ready = 0;

/* 慢通道缓冲 */
static uint16_t s_slow_raw[ADC_SLOW_NUM];

/* 零点（单位 V），三相分别标定 */
static float s_off[3] = {1.65f, 1.65f, 1.65f};
static uint8_t s_offset_ok = 0;

/* 母线电流放大器 INA180 是单向的，0A 对应 0V，但实际有几十毫伏失调；
 * 上电静止时测一次减掉，消除空载时 0.3~0.6A 的虚读数。 */
static float s_off_bus = 0.0f;

/* 真实 VDDA，由 VREFINT 反推；初始给名义值 */
static float s_vdda = 3.3f;

/* 一阶低通（ADC_GetSample 在 1kHz 任务里调用，alpha=0.02 -> 时间常数约 50ms）。
 * 实测共模漂移约 ±30 计数（±25mV），表现为 VBUS 在 11.6~13.3V 之间晃。
 * 显示和保护用滤波值；电流环要原始值，走 ADC_GetPhaseCurrents()。 */
#define ADC_LPF_ALPHA   0.02f
static float   s_lpf[5];        /* iout_a, iout_b, iout_c, ibus, vbus */
static uint8_t s_lpf_init = 0;

/* 最近一次自洽的三相电流，读缓冲失败时沿用它 */
static float s_cur_last[3];

/* 滑动平均环形缓冲。
 * 噪声 sigma=5A 时单拍瞬时值不可用于保护（50ms 峰值保持的期望峰值就是 20A，
 * 正好等于保护阈值）。8 点平均后 sigma 降到 1.77A。 */
static float   s_iph_buf[3][ADC_IPH_AVG_N];
static float   s_iph_sum[3];
static uint8_t s_iph_idx  = 0u;
static uint8_t s_iph_fill = 0u;
/* 上报用慢速滑动平均（ADC_IPH_AVG_SLOW_N 点 = 1.6ms），只给遥测/显示。
 * 和上面那份 0.4ms 的快通道互不影响：电流环和保护照样用快的。 */
static float   s_iph_sbuf[3][ADC_IPH_AVG_SLOW_N];
static float   s_iph_ssum[3];

static void force_avg_push(const float cur[3]);   /* 定义在后，20kHz 路径要用 */

/* 力估计块平均（256 点）。块满才更新 s_if_out，读者永远拿到"最近一个完整块"，
 * 不会读到半新半旧的值，也不需要大缓冲。 */
static float    s_bus_trim_a;      /* 母线零点微调，A，正数=减掉 */
static float    s_if_acc[3];
static float    s_if_out[3];
static uint16_t s_if_n;
static uint8_t s_iph_sidx  = 0u;
static uint8_t s_iph_sfill = 0u;
/* 同一次快照的瞬时值，供中断级硬过流（不能吃 0.4ms 的平均延迟） */
static float   s_iph_raw[3];
/* 最近一次算出来的共模分量 (a+b+c)/3，单位 A。
 * 扣共模之前记下来，供诊断。 */
static float   s_cm_last = 0.0f;

/* 标定结果的统计量。
 *   spread = 标定期间每相原始码的峰峰值（计数）
 *   sigma  = 标准差（计数），衡量噪声大小
 * 实测：本板 5V/V 档 spread≈150、sigma≈50 属正常水平，不是故障。 */
static uint16_t s_cal_spread[3];
static uint16_t s_cal_sigma[3];
static uint8_t  s_cal_plausible = 0;
static uint8_t  s_cal_rail = 0;      /* 标定期间有多少拍被判为贴轨 */

#define ADC_VREF_NOMINAL 3.3f
#define R_SHUNT_OHM     0.002f
/* ★★★ 改了板上的 GAIN 跳线电阻，必须同步改这里 ★★★
 *
 * 2026-12-07：R47 已拆掉，R43 本来就不装 -> GAIN 引脚悬空 -> 20 V/V。
 *   量程 ±41A，分辨率 20mA/LSB，噪声折合电流降到 5V/V 档的 1/4。
 *
 * DRV8353H 的 GAIN 引脚（pin 32）是四级输入，档位由外部电阻决定
 * （TI DRV835x 数据手册 Figure 8-25）：
 *   0 欧接 AGND          ->  5 V/V（±165A，81mA/LSB）   <- 拆 R47 之前
 *   47 欧 ±5% 接 AGND    -> 10 V/V（±82A，40mA/LSB）
 *   悬空（>500k 到 AGND）-> 20 V/V（±41A，20mA/LSB）   <- 当前
 *   0 欧接 DVDD（R43）   -> 40 V/V（±20.6A，10mA/LSB）
 *
 * 忘记改这里的后果：电流读数会差 2/4/8 倍，而且看起来"很合理"。 */
#define GAIN_PHASE      20.0f
#define GAIN_BUS        20.0f
#define AMP_PER_V_PHASE (1.0f / (R_SHUNT_OHM * GAIN_PHASE))   /* 20V/V 档 = 25 A/V */
#define VBUS_DIV_RATIO  ((124.0f + 4.7f) / 4.7f)    /* ≈27.383 */
/* 母线电压一点定标系数，默认 1.0。
 * 定标方法：接一个万用表量准的母线（比如 12.4V），读串口打印的 VBUS，
 * 令 VBUS_CAL = 万用表值 / 打印值，重新编译。 */
#define VBUS_CAL        1.0f
#define NTC_R25_OHM     10000.0f
#define NTC_B           3950.0f

/* 三相之和超过这个值就认为读数不自洽。
 *
 * 原来定 25A 是为了抓"半更新缓冲"。改成原子快照后半更新已经不可能发生，
 * 而实测本板噪声下三相之和的峰峰值就有 17.6A（221 计数），
 * 25A 只剩 1.4 倍余量，一有波动就会误判成无效 -> 电流环拿不到数据。
 * 放宽到 60A：真出现半更新时三相之和会差出上百安，仍然抓得住。 */
#define ADC_SUM_SANITY_A  60.0f

/* 标定可信度。
 *
 * 第一版是按"单拍三相原始码互相接近"筛的（阈值 64 计数）。
 * 上机实测证明这个思路是错的：三相零点 1.631/1.650/1.639V 完全正常，
 * 但单相噪声峰峰值就有 154 计数（5V/V 档下相当于 12A），
 * 20 拍里 17 拍被判废 -> 标定不可信 -> 拒绝启动，等于把好硬件拦在门外。
 *
 * 改成按绝对电平筛：只丢"接近轨"的样本。
 * 接近 0   = 放大器没工作（EN=0 睡眠态）；
 * 接近满量程 = 输入被拉到轨或断线。
 * 这两种才是真故障，而噪声是叠加在正常电平上的，不该被当成故障。
 * 噪声本身改用统计量（标准差）上报，由上层决定要不要紧。 */
#define ADC_CAL_RAIL_LO     100u     /* 低于这个码视为贴近 0V 轨 */
#define ADC_CAL_RAIL_HI     3995u    /* 高于这个码视为贴近 VDDA 轨 */
#define ADC_CAL_MIN_VALID   2u       /* 至少要有一半样本有效 */

/* VREFINT 的出厂校准值（3.3V 供电、25℃ 时的 ADC 读数） */
#define VREFINT_CAL_PTR    ((volatile uint16_t *)0x1FFF7A2AU)

static inline float raw_to_v(uint16_t raw)
{
    return (float)raw * s_vdda / 4095.0f;
}

/* 用 VREFINT 反推真实 VDDA。
 * 说明书 4.2 说放大器参考是板上 VREF_3.3V，而 ADC 参考是 VDDA，
 * 两者不同源。用 VDDA 的真实值换算，才不会因为 3.3V 偏低而整体偏大。 */
static void adc_measure_vdda(void)
{
    uint16_t cal = *VREFINT_CAL_PTR;
    uint32_t sum = 0;

    for (uint8_t i = 0; i < 8u; i++) {
        sum += s_cur_raw[ADC_CUR_VREF];
        HAL_Delay(2);
    }

    uint16_t raw = (uint16_t)(sum / 8u);
    if (cal != 0u && cal != 0xFFFFu && raw > 100u) {
        float v = ADC_VREF_NOMINAL * (float)cal / (float)raw;
        if (v > 2.7f && v < 3.6f) {         /* 越界说明算错了，保留名义值 */
            s_vdda = v;
        }
    }
}

/* ---------------- 初始化 ---------------- */

void ADC_Init(void)
{
    ADC_ChannelConfTypeDef ch = {0};

    /* ===================== ADC1：三相电流 + VREFINT，PWM 同步 ===================== */
    hadc1.Instance                   = ADC1;
    hadc1.Init.ClockPrescaler        = ADC_CLOCK_SYNC_PCLK_DIV4;   /* 84/4 = 21MHz */
    hadc1.Init.Resolution            = ADC_RESOLUTION_12B;
    hadc1.Init.ScanConvMode          = ENABLE;
    hadc1.Init.ContinuousConvMode    = DISABLE;                    /* 靠外部触发 */
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.NbrOfDiscConversion   = 0;
    hadc1.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc1.Init.ExternalTrigConv      = ADC_SOFTWARE_START;
    hadc1.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
    hadc1.Init.NbrOfConversion       = ADC_CUR_NUM;
    hadc1.Init.DMAContinuousRequests = ENABLE;
    hadc1.Init.EOCSelection          = ADC_EOC_SEQ_CONV;
    if (HAL_ADC_Init(&hadc1) != HAL_OK) {
        Error_Handler();
    }

    /* 放大器输出阻抗很低，28 周期（1.33us）足够；
     * 三路一共 3 x (28+12) = 120 周期 ≈ 5.7us，远小于 50us 的 PWM 周期。 */
    ch.SamplingTime = ADC_SAMPLETIME_28CYCLES;

    ch.Channel = ADC1_CH_IOUTA; ch.Rank = 1; HAL_ADC_ConfigChannel(&hadc1, &ch);
    ch.Channel = ADC1_CH_IOUTB; ch.Rank = 2; HAL_ADC_ConfigChannel(&hadc1, &ch);
    ch.Channel = ADC1_CH_IOUTC; ch.Rank = 3; HAL_ADC_ConfigChannel(&hadc1, &ch);

    /* VREFINT 放最后：手册要求采样时间 >= 10us，480 周期 @21MHz = 22.8us。
     * 它排在电流之后，不会影响电流的采样时刻。
     * 整个序列 3x40 + 492 = 612 周期 ≈ 29us，仍小于 50us 的 PWM 周期。 */
    ch.SamplingTime = ADC_SAMPLETIME_480CYCLES;
    ch.Channel = ADC_CHANNEL_VREFINT; ch.Rank = ADC_CUR_NUM;
    HAL_ADC_ConfigChannel(&hadc1, &ch);

    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)s_cur_raw, ADC_CUR_NUM) != HAL_OK) {
        Error_Handler();
    }

    /* ===================== ADC2：慢通道，连续扫描 ===================== */
    hadc2.Instance                   = ADC2;
    hadc2.Init.ClockPrescaler        = ADC_CLOCK_SYNC_PCLK_DIV4;
    hadc2.Init.Resolution            = ADC_RESOLUTION_12B;
    hadc2.Init.ScanConvMode          = ENABLE;
    hadc2.Init.ContinuousConvMode    = ENABLE;
    hadc2.Init.DiscontinuousConvMode = DISABLE;
    hadc2.Init.NbrOfDiscConversion   = 0;
    hadc2.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc2.Init.ExternalTrigConv      = ADC_SOFTWARE_START;
    hadc2.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
    hadc2.Init.NbrOfConversion       = ADC_SLOW_NUM;
    hadc2.Init.DMAContinuousRequests = ENABLE;
    hadc2.Init.EOCSelection          = ADC_EOC_SEQ_CONV;
    if (HAL_ADC_Init(&hadc2) != HAL_OK) {
        Error_Handler();
    }

    /* CBUS/VBUS 前面有 1k + 100nF，源阻抗约 1k，84 周期（4us）够；
     * NTC 是 10k 分压，源阻抗高，用 480 周期（22.8us）。 */
    ch.SamplingTime = ADC_SAMPLETIME_84CYCLES;
    ch.Channel = ADC1_CH_CBUS; ch.Rank = 1; HAL_ADC_ConfigChannel(&hadc2, &ch);
    ch.Channel = ADC1_CH_VBUS; ch.Rank = 2; HAL_ADC_ConfigChannel(&hadc2, &ch);

    ch.SamplingTime = ADC_SAMPLETIME_480CYCLES;
    ch.Channel = ADC1_CH_NTC;  ch.Rank = ADC_SLOW_NUM; HAL_ADC_ConfigChannel(&hadc2, &ch);

    if (HAL_ADC_Start_DMA(&hadc2, (uint32_t *)s_slow_raw, ADC_SLOW_NUM) != HAL_OK) {
        Error_Handler();
    }

    s_fast_ready = 1;           /* 从这里开始，CC4 中断每周期启动一次转换 */
    HAL_Delay(20);              /* 等两片 ADC 都扫完几轮，缓冲里是真实值 */
    adc_measure_vdda();
}

/* ---------------- 原子快照 ---------------- */

/* 一次性读出快通道三相原始码。
 *
 * 为什么必须做快照：CC4 每 50us 触发一轮 4 路转换（约 29us），
 * DMA 随时会覆盖 s_cur_raw[]。分三次读不是原子的，
 * 可能 A 来自第 N 轮、B 来自第 N+1 轮 -- 三相之间就凑不出自洽关系了。
 * 连读两遍直到两遍完全一致才采纳，最多多试几次。
 * 代价只有几十个时钟周期（<0.2us），对 20kHz 中断完全无所谓。 */
static void snap_cur3(uint16_t *a, uint16_t *b, uint16_t *c)
{
    for (uint8_t try = 0; try < 4u; try++) {
        uint16_t a1 = s_cur_raw[ADC_CUR_IOUTA];
        uint16_t b1 = s_cur_raw[ADC_CUR_IOUTB];
        uint16_t c1 = s_cur_raw[ADC_CUR_IOUTC];
        uint16_t a2 = s_cur_raw[ADC_CUR_IOUTA];
        uint16_t b2 = s_cur_raw[ADC_CUR_IOUTB];
        uint16_t c2 = s_cur_raw[ADC_CUR_IOUTC];
        if (a1 == a2 && b1 == b2 && c1 == c2) {
            *a = a1; *b = b1; *c = c1;
            return;
        }
    }
    /* 四次都没对上：DMA 正在密集写这一段。宁可用最后一组，
     * 也不要让调用方拿到"A 新 B 旧"的拼接结果。 */
    *a = s_cur_raw[ADC_CUR_IOUTA];
    *b = s_cur_raw[ADC_CUR_IOUTB];
    *c = s_cur_raw[ADC_CUR_IOUTC];
}

void ADC_GetCalInfo(float *off_v, uint16_t *spread, uint8_t *plausible)
{
    if (off_v)    { off_v[0] = s_off[0]; off_v[1] = s_off[1]; off_v[2] = s_off[2]; }
    if (spread)   { spread[0] = s_cal_spread[0]; spread[1] = s_cal_spread[1]; spread[2] = s_cal_spread[2]; }
    if (plausible){ *plausible = s_cal_plausible; }
}

void ADC_GetCalNoise(uint16_t *sigma, uint8_t *rail)
{
    if (sigma) { sigma[0] = s_cal_sigma[0]; sigma[1] = s_cal_sigma[1]; sigma[2] = s_cal_sigma[2]; }
    if (rail)  { *rail = s_cal_rail; }
}

/* 把"原始码计数"折算成相电流（A）。
 * AMP_PER_V_PHASE 是本文件内部的宏，main.c 看不到，
 * 所以在这里包一层，别让上层自己再按 LSB 换算一遍（换错了很难发现）。 */
float ADC_CountsToAmp(uint16_t counts)
{
    return (float)counts * s_vdda / 4095.0f * AMP_PER_V_PHASE;
}

/* ---------------- 标定 ---------------- */

void ADC_CalibrateOffset(uint16_t n)
{
    if (n == 0u) return;

    uint16_t ra, rb, rc;
    uint32_t sa = 0u, sb = 0u, sc = 0u;
    /* 平方和必须 64 位：N 提到 1024 后 1024 x 4095^2 = 1.7e10，早就超了 uint32 的 4.3e9。
     * 原来 N=128 时是 2.1e9 刚好没溢，把这个坑掩盖住了。 */
    uint64_t ssa = 0u, ssb = 0u, ssc = 0u;
    uint32_t sbus = 0u;                        /* 母线电流零点也一起求平均 */
    uint16_t mn[3] = {0xFFFFu, 0xFFFFu, 0xFFFFu};
    uint16_t mx[3] = {0u, 0u, 0u};
    uint16_t ok_n = 0u;
    uint16_t rail_n = 0u;

    /* 标定期间先作废：这一轮的读数一律无效，
     * 否则主循环/中断会拿着"半新半旧"的零点去算电流。 */
    s_offset_ok     = 0;
    s_cal_plausible = 0;
    s_cal_rail      = 0;

    for (uint16_t i = 0; i < n; i++) {
        snap_cur3(&ra, &rb, &rc);

        /* 只丢"贴近轨"的样本：接近 0V = 放大器没工作；接近 VDDA = 断线或拉轨。
         * 噪声再大也不该被判废 -- 第一版按三相差值筛，实测把 17/20 拍判废，
         * 结果是零点正常的板子被拒绝启动。 */
        if (ra < ADC_CAL_RAIL_LO || ra > ADC_CAL_RAIL_HI ||
            rb < ADC_CAL_RAIL_LO || rb > ADC_CAL_RAIL_HI ||
            rc < ADC_CAL_RAIL_LO || rc > ADC_CAL_RAIL_HI) {
            rail_n++;
            HAL_Delay(1);
            continue;
        }

        sa += ra; sb += rb; sc += rc;
        ssa += (uint64_t)ra * ra; ssb += (uint64_t)rb * rb; ssc += (uint64_t)rc * rc;
        sbus += s_slow_raw[ADC_SLOW_CBUS];
        if (ra < mn[0]) mn[0] = ra;  if (ra > mx[0]) mx[0] = ra;
        if (rb < mn[1]) mn[1] = rb;  if (rb > mx[1]) mx[1] = rb;
        if (rc < mn[2]) mn[2] = rc;  if (rc > mx[2]) mx[2] = rc;
        ok_n++;
        HAL_Delay(1);          /* 1ms = 20 个 PWM 周期，样本之间基本不相关 */
    }

    s_cal_rail = (rail_n > 255u) ? 255u : (uint8_t)rail_n;
    /* 母线电流零点原来只取 1 个样本，等于把 ADC2 那一拍的噪声整个当成零点。
     * 改成和相电流一样在标定循环里求平均。 */
    if (ok_n > 0u) {
        s_off_bus = raw_to_v((uint16_t)(sbus / ok_n));
    }
    s_lpf_init = 0;
    s_cur_last[0] = s_cur_last[1] = s_cur_last[2] = 0.0f;
    /* 零点变了，平均缓冲里存的是旧零点算出来的电流，必须清掉，
     * 否则新零点要等 8 拍（0.4ms）才完全生效。 */
    s_iph_sum[0] = s_iph_sum[1] = s_iph_sum[2] = 0.0f;
    s_iph_idx  = 0u;
    s_iph_fill = 0u;
    s_iph_raw[0] = s_iph_raw[1] = s_iph_raw[2] = 0.0f;
    s_cm_last = 0.0f;
    s_iph_ssum[0] = s_iph_ssum[1] = s_iph_ssum[2] = 0.0f;
    s_iph_sidx  = 0u;
    s_iph_sfill = 0u;

    if (ok_n < (uint16_t)(n / ADC_CAL_MIN_VALID) || ok_n == 0u) {
        /* 有效样本不够：保持"未标定"状态。
         * 最常见的原因是 EN=0 睡眠态放大器输出贴 0V 轨 -- 那种情况下
         * 本来也不该标定，上层会看到 s_cal_rail 很高。 */
        s_cal_spread[0] = s_cal_spread[1] = s_cal_spread[2] = 0xFFFFu;
        s_cal_sigma[0]  = s_cal_sigma[1]  = s_cal_sigma[2]  = 0xFFFFu;
        return;
    }

    uint16_t ma = (uint16_t)(sa / ok_n);
    uint16_t mb = (uint16_t)(sb / ok_n);
    uint16_t mc = (uint16_t)(sc / ok_n);

    s_off[0] = raw_to_v(ma);
    s_off[1] = raw_to_v(mb);
    s_off[2] = raw_to_v(mc);

    /* 标准差 σ = sqrt(Σx²/n - mean²)。
     * 平方和已经是 64 位（最大 1.7e10），float 只有 24 位有效数字，
     * 这里必须用 double，否则 Σx²/n - mean² 会因为舍入变成负数或错几个数量级。 */
    double inv = 1.0 / (double)ok_n;
    double va = (double)ssa * inv - (double)ma * (double)ma;
    double vb = (double)ssb * inv - (double)mb * (double)mb;
    double vc = (double)ssc * inv - (double)mc * (double)mc;
    if (va < 0.0) va = 0.0;
    if (vb < 0.0) vb = 0.0;
    if (vc < 0.0) vc = 0.0;
    s_cal_sigma[0] = (uint16_t)(sqrt(va) + 0.5);
    s_cal_sigma[1] = (uint16_t)(sqrt(vb) + 0.5);
    s_cal_sigma[2] = (uint16_t)(sqrt(vc) + 0.5);

    for (uint8_t i = 0; i < 3u; i++) {
        s_cal_spread[i] = (uint16_t)(mx[i] - mn[i]);
    }

    /* 绝对电平是否合理（必须接近 VREF/2）由 motor_start 去判：
     * EN=0 时 DRV8353 睡眠，输出被拉低到 0V，零点本来就该是 0，
     * 所以这里不能一刀切地要求 1.65V。 */
    s_cal_plausible = 1u;
    s_offset_ok     = 1u;
}/* ---------------- 采样 ---------------- */

/* 启动一次快通道转换（三相电流 + VREFINT）。
 *
 * 为什么用软件启动而不是定时器硬件触发：
 *   F4 的 ADC 规则组外部触发源里只有 TIM1_CH1/CH2/CH3，没有 CH4，
 *   而 CH1~CH3 正在驱动三相 PWM，不能拿来当触发源。
 *   所以在 TIM1_CC4 中断里写一次 SWSTART：时刻仍然锁在 PWM 周期末，
 *   抖动只有中断响应那十几个周期（<0.1us），对电流环完全够用；
 *   而且转换是"读完之后才开始"，天然不会读到半更新的缓冲。 */
void ADC_StartFastScan(void)
{
    if (!s_fast_ready) {
        return;
    }
    ADC1->CR2 |= ADC_CR2_SWSTART;
}

uint8_t ADC_GetPhaseCurrents(float *ia, float *ib, float *ic)
{
    /* 必须取原子快照：分三次裸读 s_cur_raw[] 可能拿到
     * "A 来自第 N 轮、B 来自第 N+1 轮"的拼接结果，
     * 三相之和就不再自洽，会被下面的 sanity 判成无效。 */
    uint16_t ra, rb, rc;
    snap_cur3(&ra, &rb, &rc);

    if (!s_offset_ok) {
        s_iph_raw[0] = s_iph_raw[1] = s_iph_raw[2] = 0.0f;
        *ia = *ib = *ic = 0.0f;
        return 0;
    }

    float a = (raw_to_v(ra) - s_off[0]) * AMP_PER_V_PHASE;
    float b = (raw_to_v(rb) - s_off[1]) * AMP_PER_V_PHASE;
    float c = (raw_to_v(rc) - s_off[2]) * AMP_PER_V_PHASE;

    /* 三相无中线，和必须≈0。差太多说明读到了半更新的缓冲，沿用上一组。
     * 注意阈值 ADC_SUM_SANITY_A 必须远大于噪声：实测三相之和峰峰值 17.6A，
     * 阈值给 60A 才不会把正常噪声判成"半更新"。
     * 这一步必须排在下面扣共模之前：扣掉之后 sum 恒为 0，这道检查就废了。 */
    float sum = a + b + c;
    if (sum > ADC_SUM_SANITY_A || sum < -ADC_SUM_SANITY_A) {
        s_iph_raw[0] = s_cur_last[0];
        s_iph_raw[1] = s_cur_last[1];
        s_iph_raw[2] = s_cur_last[2];
        *ia = s_cur_last[0];
        *ib = s_cur_last[1];
        *ic = s_cur_last[2];
        return 0;
    }

    /* ---- 扣共模 ----
     * 星形无中线绕组的三相电流之和物理上恒为 0，所以 (a+b+c)/3 只能是测量误差。
     * 三路 CSA 共用 DRV8353 的同一个 VREF/2，参考漂 1mV 就会让三相同时偏 0.1A
     * （5V/V 档 10mV/A）。实测 2026-12-05 17:16（354 帧）：
     *   共模均值 +0.0995A；前后半段 +0.0993 / +0.0997（不漂）；
     *   与占空比 / 转速 / 时间的相关系数 -0.03 / +0.04 / +0.01（不随工况变）；
     *   六个霍尔状态下都是 +0.080 ~ +0.117A。
     * 不扣的后果：101/110 两个状态被判成"极性反"，
     * 其余四个状态的"悬空相"读数被整体抬高。扣掉之后六个状态的导通相极性全部正确。
     *
     * 代价：单相对地短路这类"三相之和真的不为 0"的故障会被这个减法抹掉，
     * 所以上面那道 |sum|>60A 的检查必须留着（它看到的是扣之前的 sum）。 */
    float cm = sum * (1.0f / 3.0f);
    a -= cm;
    b -= cm;
    c -= cm;
    s_cm_last = cm;

    s_cur_last[0] = a;
    s_cur_last[1] = b;
    s_cur_last[2] = c;
    s_iph_raw[0]  = a;
    s_iph_raw[1]  = b;
    s_iph_raw[2]  = c;

    /* ---- 滑动平均 ----
     * 环形缓冲：先加新值，再减掉最老的那个。fill 阶段只加不减，
     * 除数用实际样本数，避免开机头几拍被"除以 8"拉低。 */
    float cur[3];
    cur[0] = a; cur[1] = b; cur[2] = c;

    if (s_iph_fill < ADC_IPH_AVG_N) {
        for (uint8_t k = 0; k < 3u; k++) {
            s_iph_buf[k][s_iph_fill] = cur[k];
            s_iph_sum[k] += cur[k];
        }
        s_iph_fill++;
    } else {
        for (uint8_t k = 0; k < 3u; k++) {
            s_iph_sum[k] += cur[k] - s_iph_buf[k][s_iph_idx];
            s_iph_buf[k][s_iph_idx] = cur[k];
        }
        s_iph_idx = (uint8_t)((s_iph_idx + 1u) % ADC_IPH_AVG_N);
    }

    float inv = 1.0f / (float)s_iph_fill;
    *ia = s_iph_sum[0] * inv;
    *ib = s_iph_sum[1] * inv;
    *ic = s_iph_sum[2] * inv;

    /* ---- 上报用慢速平均（1.6ms），和上面那份快通道互不影响 ---- */
    if (s_iph_sfill < ADC_IPH_AVG_SLOW_N) {
        for (uint8_t k = 0; k < 3u; k++) {
            s_iph_sbuf[k][s_iph_sfill] = cur[k];
            s_iph_ssum[k] += cur[k];
        }
        s_iph_sfill++;
    } else {
        for (uint8_t k = 0; k < 3u; k++) {
            s_iph_ssum[k] += cur[k] - s_iph_sbuf[k][s_iph_sidx];
            s_iph_sbuf[k][s_iph_sidx] = cur[k];
        }
        s_iph_sidx = (uint8_t)((s_iph_sidx + 1u) % ADC_IPH_AVG_SLOW_N);
    }

    /* ---- 力估计通道：256 点块平均，不随换相清零 ---- */
    force_avg_push(cur);

    return 1;
}

/* 上报用相电流：最近 ADC_IPH_AVG_SLOW_N 个 20kHz 样本的滑动平均。
 * 在主循环里读，环形缓冲由中断写；一次只读 3 个 float，不会读到撕裂值。 */
/* 每个 20kHz 周期把一拍电流推进力估计累加器，满 N 点发布一次 */
static void force_avg_push(const float cur[3])
{
    /* 必须取绝对值再累加。
     *
     * 相电流是交流：一个电周期内每相先正后负、还有两个 60 度是悬空的，
     * 直接对带符号的值做长窗口平均会趋近 0（300rpm 一个电周期 50ms，
     * 而这里窗口 12.8ms），读数会随窗口落在哪个扇区乱跳。
     *
     * 六步换相任何时刻只有两相导通、且大小相等方向相反，所以
     *   |ia|+|ib|+|ic| = 2 x 导通电流
     * 对 |i| 取平均后就等于"平均导通电流"，与力矩成正比，
     * 这才是抓持力估计要用的量。上位机算 I = (ifa+ifb+ifc)/2。 */
    s_if_acc[0] += fabsf(cur[0]);
    s_if_acc[1] += fabsf(cur[1]);
    s_if_acc[2] += fabsf(cur[2]);

    if (++s_if_n < ADC_IPH_AVG_FORCE_N) {
        return;
    }
    const float inv = 1.0f / (float)ADC_IPH_AVG_FORCE_N;
    s_if_out[0] = s_if_acc[0] * inv;
    s_if_out[1] = s_if_acc[1] * inv;
    s_if_out[2] = s_if_acc[2] * inv;
    s_if_acc[0] = s_if_acc[1] = s_if_acc[2] = 0.0f;
    s_if_n = 0u;
}

void ADC_SetBusTrim(float amps)
{
    s_bus_trim_a = amps;
}

float ADC_GetBusTrim(void)
{
    return s_bus_trim_a;
}

void ADC_GetPhaseCurrentsForce(float *ia, float *ib, float *ic)
{
    *ia = s_if_out[0];
    *ib = s_if_out[1];
    *ic = s_if_out[2];
}

uint16_t ADC_GetForceFill(void)
{
    return s_if_n;
}

void ADC_GetPhaseCurrentsSlow(float *ia, float *ib, float *ic)
{
    if (s_iph_sfill == 0u) {
        *ia = *ib = *ic = 0.0f;
        return;
    }
    float inv = 1.0f / (float)s_iph_sfill;
    *ia = s_iph_ssum[0] * inv;
    *ib = s_iph_ssum[1] * inv;
    *ic = s_iph_ssum[2] * inv;
}

/* 换相时调用：清空上报用的慢速滑动平均。
 *
 * 为什么必须清：32 点 = 1.6ms，而 300rpm 下一个霍尔状态只有 8.33ms，
 * 也就是约 19% 的上报帧的窗口会跨过换相，把相邻状态的导通电流混进
 * 本状态的"悬空相"。实测 2026-12-05 17:29（FW 1.9）：
 *   每组去掉最外侧 20% 的帧之后，悬空相均值
 *     001 +0.136 -> +0.027    011 -0.047 -> -0.008
 *     100 +0.062 -> +0.005    101 -0.084 -> -0.015
 *   残差几乎全部由这条尾巴贡献。清空之后缓冲里只留同一个霍尔状态内的
 *   样本，上报值不再跨状态。
 *
 * 代价：换相后 1.6ms 内上报的帧样本数不足，噪声比满缓冲大（均值仍无偏）。
 * 上位机按状态分组求均值时这只会抬高标准差，不会引入偏差。
 *
 * 只在 20kHz 的 TIM1_CC4 中断里被调用（Hall_Sample -> Hall_OnEdge），
 * 和写这个缓冲的是同一个中断，不存在抢缓冲的问题。 */
void ADC_ResetSlowAvg(void)
{
    s_iph_ssum[0] = s_iph_ssum[1] = s_iph_ssum[2] = 0.0f;
    s_iph_sidx  = 0u;
    s_iph_sfill = 0u;
}

void ADC_GetPhaseRaw(float *ia, float *ib, float *ic)
{
    *ia = s_iph_raw[0];
    *ib = s_iph_raw[1];
    *ic = s_iph_raw[2];
}

/* 最近一次 ADC_GetPhaseCurrents() 里扣掉的共模分量 (a+b+c)/3，单位 A。
 * 正常应该在 0 附近（几十毫安量级）；如果它稳定偏离 0，说明三路 CSA 的
 * 零点整体漂了 —— 2026-12-05 17:16 实测就是 +0.0995A/相。 */
float ADC_GetCommonMode(void)
{
    return s_cm_last;
}

void ADC_GetRawCodes(uint16_t *cur, uint16_t *slow)
{
    uint16_t ra, rb, rc;
    snap_cur3(&ra, &rb, &rc);
    cur[ADC_CUR_IOUTA] = ra;
    cur[ADC_CUR_IOUTB] = rb;
    cur[ADC_CUR_IOUTC] = rc;
    cur[ADC_CUR_VREF]  = s_cur_raw[ADC_CUR_VREF];
    for (uint8_t i = 0; i < ADC_SLOW_NUM; i++) {
        slow[i] = s_slow_raw[i];
    }
}

void ADC_GetSample(drv_sample_t *out)
{
    uint16_t cur[ADC_CUR_NUM], slow[ADC_SLOW_NUM];
    ADC_GetRawCodes(cur, slow);

    out->raw[ADC_IDX_IOUTA] = cur[ADC_CUR_IOUTA];
    out->raw[ADC_IDX_IOUTB] = cur[ADC_CUR_IOUTB];
    out->raw[ADC_IDX_IOUTC] = cur[ADC_CUR_IOUTC];
    out->raw[ADC_IDX_VREF]  = cur[ADC_CUR_VREF];
    out->raw[ADC_IDX_CBUS]  = slow[ADC_SLOW_CBUS];
    out->raw[ADC_IDX_VBUS]  = slow[ADC_SLOW_VBUS];
    out->raw[ADC_IDX_NTC]   = slow[ADC_SLOW_NTC];

    float va = raw_to_v(out->raw[ADC_IDX_IOUTA]);
    float vb = raw_to_v(out->raw[ADC_IDX_IOUTB]);
    float vc = raw_to_v(out->raw[ADC_IDX_IOUTC]);

    out->iout_a = (va - s_off[0]) * AMP_PER_V_PHASE;
    out->iout_b = (vb - s_off[1]) * AMP_PER_V_PHASE;
    out->iout_c = (vc - s_off[2]) * AMP_PER_V_PHASE;

    float vbus_i = raw_to_v(out->raw[ADC_IDX_CBUS]) - s_off_bus;
    if (vbus_i < 0.0f) vbus_i = 0.0f;          /* 单向放大器，负值只可能是噪声 */
    out->ibus = vbus_i / (R_SHUNT_OHM * GAIN_BUS) - s_bus_trim_a;
    if (out->ibus < 0.0f) {
        out->ibus = 0.0f;
    }

    out->vbus = raw_to_v(out->raw[ADC_IDX_VBUS]) * VBUS_DIV_RATIO * VBUS_CAL;

    float vn = raw_to_v(out->raw[ADC_IDX_NTC]);
    if (vn <= 0.01f || vn >= (s_vdda - 0.01f)) {
        out->temp_c = -99.0f;                      /* 未接 NTC 或断线 */
    } else {
        float r = NTC_R25_OHM * vn / (s_vdda - vn);
        float inv_t = (1.0f / 298.15f) + (logf(r / NTC_R25_OHM) / NTC_B);
        out->temp_c = (1.0f / inv_t) - 273.15f;
    }

    out->offset_ok = s_offset_ok;

    /* ---- 显示/保护用的低通值 ---- */
    if (!s_lpf_init) {
        s_lpf[0] = out->iout_a;
        s_lpf[1] = out->iout_b;
        s_lpf[2] = out->iout_c;
        s_lpf[3] = out->ibus;
        s_lpf[4] = out->vbus;
        s_lpf_init = 1;
    } else {
        s_lpf[0] += ADC_LPF_ALPHA * (out->iout_a - s_lpf[0]);
        s_lpf[1] += ADC_LPF_ALPHA * (out->iout_b - s_lpf[1]);
        s_lpf[2] += ADC_LPF_ALPHA * (out->iout_c - s_lpf[2]);
        s_lpf[3] += ADC_LPF_ALPHA * (out->ibus   - s_lpf[3]);
        s_lpf[4] += ADC_LPF_ALPHA * (out->vbus   - s_lpf[4]);
    }
    out->iout_a = s_lpf[0];
    out->iout_b = s_lpf[1];
    out->iout_c = s_lpf[2];
    out->ibus   = s_lpf[3];
    out->vbus   = s_lpf[4];
}

float ADC_GetVdda(void)
{
    return s_vdda;
}

/* ---------------- HAL 回调 ---------------- */

void HAL_ADC_MspInit(ADC_HandleTypeDef *hadc)
{
    GPIO_InitTypeDef gpio = {0};

    if (hadc->Instance == ADC1) {
        __HAL_RCC_ADC1_CLK_ENABLE();
        __HAL_RCC_GPIOA_CLK_ENABLE();
        __HAL_RCC_GPIOB_CLK_ENABLE();
        __HAL_RCC_GPIOC_CLK_ENABLE();

        /* 六路模拟脚在这里一次配完（ADC2 复用同一批引脚配置） */
        gpio.Mode  = GPIO_MODE_ANALOG;
        gpio.Pull  = GPIO_NOPULL;
        gpio.Speed = GPIO_SPEED_FREQ_LOW;

        gpio.Pin = ADC_IOUTA_PIN | ADC_IOUTB_PIN;
        HAL_GPIO_Init(GPIOA, &gpio);
        gpio.Pin = ADC_IOUTC_PIN | ADC_CBUS_PIN;
        HAL_GPIO_Init(GPIOB, &gpio);
        gpio.Pin = ADC_VBUS_PIN | ADC_NTC_PIN;
        HAL_GPIO_Init(GPIOC, &gpio);

        /* DMA2_Stream0 / Channel0 = ADC1 */
        __HAL_RCC_DMA2_CLK_ENABLE();
        hdma_adc1.Instance                 = DMA2_Stream0;
        hdma_adc1.Init.Channel             = DMA_CHANNEL_0;
        hdma_adc1.Init.Direction           = DMA_PERIPH_TO_MEMORY;
        hdma_adc1.Init.PeriphInc           = DMA_PINC_DISABLE;
        hdma_adc1.Init.MemInc              = DMA_MINC_ENABLE;
        hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
        hdma_adc1.Init.MemDataAlignment    = DMA_MDATAALIGN_HALFWORD;
        hdma_adc1.Init.Mode                = DMA_CIRCULAR;
        hdma_adc1.Init.Priority            = DMA_PRIORITY_VERY_HIGH;
        hdma_adc1.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
        if (HAL_DMA_Init(&hdma_adc1) != HAL_OK) {
            Error_Handler();
        }
        __HAL_LINKDMA(hadc, DMA_Handle, hdma_adc1);
        return;
    }

    if (hadc->Instance == ADC2) {
        __HAL_RCC_ADC2_CLK_ENABLE();

        /* DMA2_Stream2 / Channel1 = ADC2 */
        __HAL_RCC_DMA2_CLK_ENABLE();
        hdma_adc2.Instance                 = DMA2_Stream2;
        hdma_adc2.Init.Channel             = DMA_CHANNEL_1;
        hdma_adc2.Init.Direction           = DMA_PERIPH_TO_MEMORY;
        hdma_adc2.Init.PeriphInc           = DMA_PINC_DISABLE;
        hdma_adc2.Init.MemInc              = DMA_MINC_ENABLE;
        hdma_adc2.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
        hdma_adc2.Init.MemDataAlignment    = DMA_MDATAALIGN_HALFWORD;
        hdma_adc2.Init.Mode                = DMA_CIRCULAR;
        hdma_adc2.Init.Priority            = DMA_PRIORITY_LOW;
        hdma_adc2.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
        if (HAL_DMA_Init(&hdma_adc2) != HAL_OK) {
            Error_Handler();
        }
        __HAL_LINKDMA(hadc, DMA_Handle, hdma_adc2);
        return;
    }
}
