/**
  ******************************************************************************
  * @file    bsp_hall.c
  * @brief   霍尔读取与测速
  *
  * 状态序（正转）：100 -> 110 -> 010 -> 011 -> 001 -> 101 -> 100
  * 相邻两次跳变只变一位，据此判断方向；跳变次数对不上就是毛刺，只更新状态不计数。
  ******************************************************************************
  */

#include "main.h"
#include "bsp_hall.h"
#include "bsp_time.h"

static volatile hall_info_t s_hall;
static volatile uint32_t    s_last_change_ms;
static volatile uint32_t    s_last_edge_us;     /* 上一次被接受的边沿时刻，用于消隐 */
static volatile uint8_t     s_pend_raw;         /* 待确认的新电平 */
static volatile uint8_t     s_pend_cnt;         /* 连续一致的次数 */
static uint8_t              s_inited;

/* 霍尔 3bit -> 换相步（与 bsp_drv8353.c 的 HALL2STEP 必须一致） */
static const int8_t HALL2STEP[8] = { -1, 4, 2, 3, 0, 5, 1, -1 };

/* ---------------- 弱回调 ---------------- */

__weak void Hall_OnEdge(uint8_t raw)
{
    (void)raw;
}

/* ---------------- 初始化 ---------------- */

void Hall_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    HALL_GPIO_CLK_ENABLE();

    /* 不用 EXTI：PWM 的 20kHz 开关噪声会直接把边沿中断打爆（实测每秒 2 万次）。
     * 改成普通输入，由 TIM1 的 CC4 中断在 PWM 周期中点采样（见 Hall_Sample）。 */
    gpio.Mode  = GPIO_MODE_INPUT;
    gpio.Pull  = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;

    gpio.Pin = HALL_A_PIN;
    HAL_GPIO_Init(HALL_A_PORT, &gpio);
    gpio.Pin = HALL_B_PIN;
    HAL_GPIO_Init(HALL_B_PORT, &gpio);
    gpio.Pin = HALL_C_PIN;
    HAL_GPIO_Init(HALL_C_PORT, &gpio);

    s_hall.raw    = Hall_ReadRaw();
    s_hall.step   = HALL2STEP[s_hall.raw & 0x07u];
    s_hall.dir    = 0;
    s_hall.count  = 0;
    s_hall.edges  = 0;
    s_hall.period_us = 0;
    s_hall.last_us   = TIME_Micros();
    s_hall.valid     = 0;
    s_last_change_ms = HAL_GetTick();
    s_pend_raw = s_hall.raw;
    s_pend_cnt = 0;
    s_inited = 1;
}

uint8_t Hall_ReadRaw(void)
{
    uint8_t a = (HAL_GPIO_ReadPin(HALL_A_PORT, HALL_A_PIN) == GPIO_PIN_SET) ? 1u : 0u;
    uint8_t b = (HAL_GPIO_ReadPin(HALL_B_PORT, HALL_B_PIN) == GPIO_PIN_SET) ? 1u : 0u;
    uint8_t c = (HAL_GPIO_ReadPin(HALL_C_PORT, HALL_C_PIN) == GPIO_PIN_SET) ? 1u : 0u;
    return (uint8_t)((a << 2) | (b << 1) | c);
}

/* ---------------- 采样与状态更新 ---------------- */

/* 只在 PWM 周期中点调用（TIM1 CC4 中断，20kHz）。
 *
 * 为什么这么干：PWM 一开，霍尔线上会耦合出 20kHz 的尖峰，用 EXTI 抓边沿的话
 * 每秒能收到 2 万个假边沿（实测）。改成固定时刻采样 + 连续 N 次一致才认，
 * 尖峰活不过 150us 就被丢掉，而真实换相在 3000rpm 时能稳定 476us 以上。
 *
 * 采样点选在周期中点（CCR4 = ARR/2）：此时离上一次开关边沿已经过了 25us，
 * 振铃基本衰减完，采到的电平最干净。 */
#define HALL_CONFIRM_N   3u         /* 连续 3 次（约 150us）一致才认 */
#define HALL_BLANK_US    120u       /* 两次有效边沿最小间隔 */

static void hall_apply(uint8_t raw, uint32_t now)
{
    int8_t st = HALL2STEP[raw & 0x07u];

    if (st < 0) {
        /* 000 / 111：线序错误或某根霍尔断线，不动计数器 */
        s_hall.raw  = raw;
        s_hall.step = -1;
        return;
    }

    if ((uint32_t)(now - s_last_edge_us) < HALL_BLANK_US) {
        return;                     /* 太密，判为干扰 */
    }

    uint32_t dt = now - s_hall.last_us;
    if (dt == 0u) {
        dt = 1u;
    }

    if (s_hall.valid && s_hall.step >= 0) {
        int8_t diff = (int8_t)((st - s_hall.step + 6) % 6);
        if (diff == 1) {
            s_hall.dir = 1;
            s_hall.count++;
        } else if (diff == 5) {
            s_hall.dir = -1;
            s_hall.count--;
        } else {
            /* 跳两格以上：毛刺，只更新状态，不计数、不更新时间基准 */
            s_hall.raw  = raw;
            s_hall.step = st;
            return;
        }
    }

    /* 一阶平滑，抑制单周期抖动 */
    if (s_hall.period_us == 0u) {
        s_hall.period_us = dt;
    } else {
        s_hall.period_us = (s_hall.period_us * 3u + dt) / 4u;
    }

    s_hall.last_us   = now;
    s_last_edge_us   = now;
    s_hall.raw       = raw;
    s_hall.step      = st;
    s_hall.edges++;
    s_hall.valid     = 1;
    s_last_change_ms = HAL_GetTick();

    Hall_OnEdge(raw);
}

void Hall_Sample(void)
{
    if (!s_inited) {
        return;
    }

    uint8_t raw = Hall_ReadRaw();

    if (raw == s_hall.raw) {            /* 和当前状态一致，清掉待确认计数 */
        s_pend_raw = raw;
        s_pend_cnt = 0;
        return;
    }

    if (raw != s_pend_raw) {            /* 又变了，重新开始确认 */
        s_pend_raw = raw;
        s_pend_cnt = 0;
        return;
    }

    if (s_pend_cnt < 250u) {
        s_pend_cnt++;
    }
    if (s_pend_cnt >= HALL_CONFIRM_N) {
        s_pend_cnt = 0;
        hall_apply(raw, TIME_Micros());
    }
}

/* 1ms 兜底：CC4 中断万一没起来，这里也能以 1kHz 采到（低速够用） */
void Hall_PollUpdate(void)
{
    Hall_Sample();
}

/* ---------------- 查询 ---------------- */

void Hall_GetCopy(hall_info_t *out)
{
    __disable_irq();
    *out = *(hall_info_t *)&s_hall;
    __enable_irq();
}

float Hall_GetElecFreqHz(void)
{
    uint32_t p = s_hall.period_us;
    /* 周期短到 150us 以下（>1.1 万转）一定是干扰，不当真 */
    if (p < 150u) return 0.0f;
    return 1000000.0f / (6.0f * (float)p);
}

float Hall_GetSpeedRpm(uint8_t pole_pairs)
{
    uint32_t p = s_hall.period_us;
    /* 周期短到 150us 以下（>1.1 万转）一定是干扰，直接报 0，别显示三万转 */
    if (pole_pairs == 0u || p < 150u) return 0.0f;
    /* 300ms 没有新边沿就当作已停转，否则会一直显示上一次的转速 */
    if (Hall_IsStalled(300u)) return 0.0f;
    return 60000000.0f / ((float)p * 6.0f * (float)pole_pairs);
}


float Hall_GetElecAngleDeg(void)
{
    int8_t st = s_hall.step;
    if (st < 0) return 0.0f;
    return (float)st * 60.0f;
}

void Hall_Reset(void)
{
    __disable_irq();
    /* 注意：这里不清 count -- 位置控制要用绝对位置，
     * 每次启停都清零的话位置就丢了。清零请用 Hall_ZeroCount()。 */
    s_hall.edges    = 0;
    s_hall.period_us = 0;
    s_hall.dir      = 0;
    s_hall.valid    = 0;
    s_hall.last_us  = TIME_Micros();
    __enable_irq();
}

int32_t Hall_GetCount(void)
{
    return s_hall.count;
}

int8_t Hall_GetDir(void)
{
    return s_hall.dir;
}

void Hall_ZeroCount(void)
{
    __disable_irq();
    s_hall.count = 0;
    __enable_irq();
}

uint8_t Hall_IsStalled(uint32_t timeout_ms)
{
    if (!s_hall.valid) {
        return 1u;
    }
    return ((HAL_GetTick() - s_last_change_ms) > timeout_ms) ? 1u : 0u;
}

/* 诊断：把测速链路的三个闸门全部暴露。
 * 不在这里做任何修复判断，只如实上报，让上位机/串口日志能直接定位。 */
void Hall_GetDiag(hall_diag_t *out)
{
    uint32_t p;
    uint8_t  valid;

    __disable_irq();
    p        = s_hall.period_us;
    valid    = s_hall.valid;
    out->raw       = s_hall.raw;
    out->step      = s_hall.step;
    out->dir       = s_hall.dir;
    out->count     = s_hall.count;
    out->edges     = s_hall.edges;
    out->period_us = p;
    out->since_edge_ms = (uint32_t)(HAL_GetTick() - s_last_change_ms);
    __enable_irq();

    out->live = Hall_ReadRaw();

    out->valid       = valid;
    out->gate_period = (p < 150u) ? 1u : 0u;
    out->gate_valid  = (valid == 0u) ? 1u : 0u;
    out->gate_stall  = (out->since_edge_ms > 300u) ? 1u : 0u;
    out->stalled     = Hall_IsStalled(300u);
    out->rpm         = 0.0f;      /* 由调用方按自己的极对数再算一次 */
}
