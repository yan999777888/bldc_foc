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
  *          CC4 设在 ARR-700，此刻下桥已全部打开，三个低边采样电阻
  *          同时有电流流过，是低边采样的正确时刻。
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

#define ADC_VREF_NOMINAL 3.3f
#define R_SHUNT_OHM     0.002f
/* ★★★ 改了板上的 GAIN 跳线电阻，必须同步改这里 ★★★
 * 板上现状：R47 = 0 欧接 AGND          ->  5 V/V（量程 +-165A，81mA/LSB）
 * 拆 R47、R43 不装（GAIN 悬空 >500k）  -> 20 V/V（量程 +-41A，20mA/LSB）★推荐
 * 装 R43 = 0 欧接 DVDD                -> 40 V/V（量程 +-20.6A，10mA/LSB）
 * 依据 TI DRV835x 数据手册 Figure 8-25 的四级输入表。
 * 忘记改这里的后果：电流读数会差 4 倍或 8 倍，而且看起来"很合理"。 */
#define GAIN_PHASE      5.0f
#define GAIN_BUS        20.0f
#define AMP_PER_V_PHASE (1.0f / (R_SHUNT_OHM * GAIN_PHASE))   /* 100 A/V */
#define VBUS_DIV_RATIO  ((124.0f + 4.7f) / 4.7f)    /* ≈27.383 */
/* 母线电压一点定标系数，默认 1.0。
 * 定标方法：接一个万用表量准的母线（比如 12.4V），读串口打印的 VBUS，
 * 令 VBUS_CAL = 万用表值 / 打印值，重新编译。 */
#define VBUS_CAL        1.0f
#define NTC_R25_OHM     10000.0f
#define NTC_B           3950.0f

/* 三相之和超过这个值就认为读到了"半更新"的缓冲（正常应≈0） */
#define ADC_SUM_SANITY_A  25.0f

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

/* ---------------- 标定 ---------------- */

void ADC_CalibrateOffset(uint16_t n)
{
    if (n == 0u) return;

    float sa = 0.0f, sb = 0.0f, sc = 0.0f, sb_bus = 0.0f;
    for (uint16_t i = 0; i < n; i++) {
        /* 快通道由 PWM 触发，20kHz 刷新，直接读就是最新的 */
        sa += raw_to_v(s_cur_raw[ADC_CUR_IOUTA]);
        sb += raw_to_v(s_cur_raw[ADC_CUR_IOUTB]);
        sc += raw_to_v(s_cur_raw[ADC_CUR_IOUTC]);
        sb_bus += raw_to_v(s_slow_raw[ADC_SLOW_CBUS]);
        HAL_Delay(2);
    }
    s_off[0] = sa / (float)n;
    s_off[1] = sb / (float)n;
    s_off[2] = sc / (float)n;
    s_off_bus = sb_bus / (float)n;
    s_offset_ok = 1;
    s_lpf_init  = 0;            /* 归零了，滤波器重新起步，免得旧值漂 */
    s_cur_last[0] = s_cur_last[1] = s_cur_last[2] = 0.0f;
}

/* ---------------- 采样 ---------------- */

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
    /* 先把三个原始码一次性读出来：
     * CC4 同时触发 ADC 和中断，进中断时缓冲里还是上一周期的完整数据，
     * 但 1.3us 后就会被本轮第一路转换覆盖，所以必须先取快照再算。 */
    uint16_t ra = s_cur_raw[ADC_CUR_IOUTA];
    uint16_t rb = s_cur_raw[ADC_CUR_IOUTB];
    uint16_t rc = s_cur_raw[ADC_CUR_IOUTC];

    if (!s_offset_ok) {
        *ia = *ib = *ic = 0.0f;
        return 0;
    }

    float a = (raw_to_v(ra) - s_off[0]) * AMP_PER_V_PHASE;
    float b = (raw_to_v(rb) - s_off[1]) * AMP_PER_V_PHASE;
    float c = (raw_to_v(rc) - s_off[2]) * AMP_PER_V_PHASE;

    /* 三相无中线，和必须≈0。差太多说明读到了半更新的缓冲，沿用上一组 */
    float sum = a + b + c;
    if (sum > ADC_SUM_SANITY_A || sum < -ADC_SUM_SANITY_A) {
        *ia = s_cur_last[0];
        *ib = s_cur_last[1];
        *ic = s_cur_last[2];
        return 0;
    }

    s_cur_last[0] = a;
    s_cur_last[1] = b;
    s_cur_last[2] = c;
    *ia = a; *ib = b; *ic = c;
    return 1;
}

void ADC_GetRawCodes(uint16_t *cur, uint16_t *slow)
{
    for (uint8_t i = 0; i < ADC_CUR_NUM; i++) {
        cur[i] = s_cur_raw[i];
    }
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
    out->ibus = vbus_i / (R_SHUNT_OHM * GAIN_BUS);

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
