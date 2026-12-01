/**
  ******************************************************************************
  * @file    bsp_adc.c
  * @brief   功率板六路模拟量：三相相电流 / 母线电流 / 母线电压 / NTC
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
  ******************************************************************************
  */

#include "main.h"
#include "bsp_adc.h"
#include <math.h>

ADC_HandleTypeDef  hadc1;
DMA_HandleTypeDef  hdma_adc1;

static uint16_t s_adc_buf[ADC_CH_NUM];

/* 零点（单位 V），三相分别标定 */
static float s_off[3] = {1.65f, 1.65f, 1.65f};
static uint8_t s_offset_ok = 0;

/* 母线电流放大器 INA180 是单向的，0A 对应 0V，但仍有几十毫伏失调，
 * 上电静止时测一次当作零点减掉（实测会带来 0.3~0.6A 的虚读数） */
static float s_off_bus = 0.0f;

/* 真实 VDDA，由 VREFINT 反推；初始给名义值 */
static float s_vdda = 3.3f;

/* 一阶低通：ADC_GetSample 在 1kHz 任务里调用，alpha=0.02 -> 时间常数约 50ms。
 * 实测各通道有 ±30 计数（约 ±25mV）的共模漂移，主要表现为 VBUS 在 11.6~13.3V 之间晃、
 * 相电流空载读 ±5A。主因是两块板之间地线上的开关电流压降（共模），不是分压算错。
 * 显示和保护用滤波值；以后做电流环要用原始值，直接读 out->raw。 */
#define ADC_LPF_ALPHA   0.02f
static float   s_lpf[5];        /* iout_a, iout_b, iout_c, ibus, vbus */
static uint8_t s_lpf_init = 0;

#define ADC_VREF_NOMINAL 3.3f
#define R_SHUNT_OHM     0.002f
#define GAIN_PHASE      5.0f
#define GAIN_BUS        20.0f
#define VBUS_DIV_RATIO  ((124.0f + 4.7f) / 4.7f)    /* ≈27.383 */
/* 母线电压一点定标系数：默认 1.0。
 * 定标方法：接一个万用表量过的稳定母线（例如 12.4V），读串口打印的 VBUS，
 * 令 VBUS_CAL = 万用表值 / 打印值，再重编译。 */
#define VBUS_CAL        1.0f
#define NTC_R25_OHM     10000.0f
#define NTC_B           3950.0f

/* VREFINT 出厂校准值：3.3V 供电、25℃ 时的 ADC 读数 */
#define VREFINT_CAL_PTR    ((volatile uint16_t *)0x1FFF7A2AU)

static inline float raw_to_v(uint16_t raw)
{
    return (float)raw * s_vdda / 4095.0f;
}

/* 用 VREFINT 反推真实 VDDA。
 * 说明书 4.2 说放大器参考是板上 VREF_3.3V，而 ADC 参考是 VDDA，
 * 两者不是同源；把 VDDA 测出来，换算电流时至少不会因为 3.3V 偏高偏低而整体偏。 */
static void adc_measure_vdda(void)
{
    uint16_t cal = *VREFINT_CAL_PTR;
    uint32_t sum = 0;

    for (uint8_t i = 0; i < 8u; i++) {
        sum += s_adc_buf[ADC_IDX_VREF];
        HAL_Delay(2);
    }

    uint16_t raw = (uint16_t)(sum / 8u);
    if (cal != 0u && cal != 0xFFFFu && raw > 100u) {
        float v = ADC_VREF_NOMINAL * (float)cal / (float)raw;
        if (v > 2.7f && v < 3.6f) {         /* 越界说明读错了，回退名义值 */
            s_vdda = v;
        }
    }
}

/* ---------------- 初始化 ---------------- */

void ADC_Init(void)
{
    ADC_ChannelConfTypeDef ch = {0};

    hadc1.Instance                   = ADC1;
    hadc1.Init.ClockPrescaler        = ADC_CLOCK_SYNC_PCLK_DIV4;   /* 84/4 = 21MHz */
    hadc1.Init.Resolution            = ADC_RESOLUTION_12B;
    hadc1.Init.ScanConvMode          = ENABLE;
    hadc1.Init.ContinuousConvMode    = ENABLE;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.NbrOfDiscConversion   = 0;
    hadc1.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc1.Init.ExternalTrigConv      = ADC_SOFTWARE_START;
    hadc1.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
    hadc1.Init.NbrOfConversion       = ADC_CH_NUM;
    hadc1.Init.DMAContinuousRequests = ENABLE;
    hadc1.Init.EOCSelection          = ADC_EOC_SEQ_CONV;
    if (HAL_ADC_Init(&hadc1) != HAL_OK) {
        Error_Handler();
    }

    /* rank 顺序必须和 ADC_IDX_xxx 一致 */
    ch.SamplingTime = ADC_SAMPLETIME_480CYCLES;

    ch.Channel = ADC1_CH_IOUTA; ch.Rank = 1; HAL_ADC_ConfigChannel(&hadc1, &ch);
    ch.Channel = ADC1_CH_IOUTB; ch.Rank = 2; HAL_ADC_ConfigChannel(&hadc1, &ch);
    ch.Channel = ADC1_CH_IOUTC; ch.Rank = 3; HAL_ADC_ConfigChannel(&hadc1, &ch);
    ch.Channel = ADC1_CH_CBUS;  ch.Rank = 4; HAL_ADC_ConfigChannel(&hadc1, &ch);
    ch.Channel = ADC1_CH_VBUS;  ch.Rank = 5; HAL_ADC_ConfigChannel(&hadc1, &ch);
    ch.Channel = ADC1_CH_NTC;   ch.Rank = 6; HAL_ADC_ConfigChannel(&hadc1, &ch);

    /* 第 7 路：内部基准 VREFINT。手册要求采样时间 >= 10us，
     * 这里 480 周期 @21MHz 约 23us，够。 */
    ch.Channel = ADC_CHANNEL_VREFINT; ch.Rank = 7;
    HAL_ADC_ConfigChannel(&hadc1, &ch);

    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)s_adc_buf, ADC_CH_NUM) != HAL_OK) {
        Error_Handler();
    }

    HAL_Delay(20);              /* 等第一轮扫描填满缓冲区 */
    adc_measure_vdda();
}

/* ---------------- 零点标定 ---------------- */

void ADC_CalibrateOffset(uint16_t n)
{
    if (n == 0u) return;

    float sa = 0.0f, sb = 0.0f, sc = 0.0f, sb_bus = 0.0f;
    for (uint16_t i = 0; i < n; i++) {
        sa += raw_to_v(s_adc_buf[ADC_IDX_IOUTA]);
        sb += raw_to_v(s_adc_buf[ADC_IDX_IOUTB]);
        sc += raw_to_v(s_adc_buf[ADC_IDX_IOUTC]);
        sb_bus += raw_to_v(s_adc_buf[ADC_IDX_CBUS]);
        HAL_Delay(2);
    }
    s_off[0] = sa / (float)n;
    s_off[1] = sb / (float)n;
    s_off[2] = sc / (float)n;
    s_off_bus = sb_bus / (float)n;
    s_offset_ok = 1;
    s_lpf_init  = 0;            /* 零点变了，滤波器重新起步，免得带着旧值漂 */
}

/* ---------------- 采样 ---------------- */

void ADC_GetSample(drv_sample_t *out)
{
    /* DMA 在后台循环刷新，这里拷一份快照 */
    for (uint8_t i = 0; i < ADC_CH_NUM; i++) {
        out->raw[i] = s_adc_buf[i];
    }

    float va = raw_to_v(out->raw[ADC_IDX_IOUTA]);
    float vb = raw_to_v(out->raw[ADC_IDX_IOUTB]);
    float vc = raw_to_v(out->raw[ADC_IDX_IOUTC]);

    out->iout_a = (va - s_off[0]) / (R_SHUNT_OHM * GAIN_PHASE);
    out->iout_b = (vb - s_off[1]) / (R_SHUNT_OHM * GAIN_PHASE);
    out->iout_c = (vc - s_off[2]) / (R_SHUNT_OHM * GAIN_PHASE);

    float vbus_i = raw_to_v(out->raw[ADC_IDX_CBUS]) - s_off_bus;
    if (vbus_i < 0.0f) vbus_i = 0.0f;          /* 单向采样，负值只可能是噪声 */
    out->ibus = vbus_i / (R_SHUNT_OHM * GAIN_BUS);

    out->vbus = raw_to_v(out->raw[ADC_IDX_VBUS]) * VBUS_DIV_RATIO * VBUS_CAL;

    float vn = raw_to_v(out->raw[ADC_IDX_NTC]);
    if (vn <= 0.01f || vn >= (s_vdda - 0.01f)) {
        out->temp_c = -99.0f;                      /* 未接 NTC 或开路 */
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
    if (hadc->Instance != ADC1) {
        return;
    }

    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_ADC1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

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
    hdma_adc1.Init.Priority            = DMA_PRIORITY_HIGH;
    hdma_adc1.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_adc1) != HAL_OK) {
        Error_Handler();
    }
    __HAL_LINKDMA(hadc, DMA_Handle, hdma_adc1);
}
