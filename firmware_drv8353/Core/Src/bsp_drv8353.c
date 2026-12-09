/**
  ******************************************************************************
  * @file    bsp_drv8353.c
  * @brief   POWER_DRV8353HR_V1 功率板驱动
  *
  * 硬件对应关系：
  *   TIM1_CH1/CH1N -> INHA/INLA -> A 相上下桥
  *   TIM1_CH2/CH2N -> INHB/INLB -> B 相上下桥
  *   TIM1_CH3/CH3N -> INHC/INLC -> C 相上下桥
  *
  * 六步换相为什么要三个相位状态：
  *   任一时刻只有两相导通（一相 PWM、一相常通低边），第三相必须悬空。
  *   "常通低边" = CHx 占空比 0（上桥关、下桥开）；
  *   "悬空"     = 把该通道 CCxE/CCxNE 都清 0，两管都关，靠 OSSR 保证输出为低。
  ******************************************************************************
  */

#include "main.h"
#include "bsp_drv8353.h"

static TIM_HandleTypeDef htim1;

static uint8_t  s_step   = 0;
static int8_t   s_dir    = 1;        /* +1 正转 / -1 反转 */


static uint8_t  s_gate_on = 0;      /* 栅极是否已使能 */
static float    s_duty   = 0.0f;
static uint16_t s_ccr    = 0;

/* 当前实际接线用的 PWM 相（已经过方向交换）。
 * 必须有这个变量：s_step 存的是"未交换"的步号，反转时 apply_step 做了
 * 高边/低边对调 交换，如果 DRV_SetDuty 还按 STEP_TBL[s_step].pwm 去写，
 * 就会写到另一相上（实测表现为反转时占空比加到"低边常通相"上）。 */
static uint8_t  s_pwm_ph = PH_C;

/* 六步换相表：pwm=走 PWM 的相，low=低边常通的相，flo=悬空的相
 * 状态序：100 -> 110 -> 010 -> 011 -> 001 -> 101 -> 100（正转） */
static const struct { uint8_t pwm, low, flo; } STEP_TBL[6] = {
    { PH_C, PH_B, PH_A },   /* step0: C+ B-  霍尔 100 */
    { PH_C, PH_A, PH_B },   /* step1: C+ A-  霍尔 110 */
    { PH_B, PH_A, PH_C },   /* step2: B+ A-  霍尔 010 */
    { PH_B, PH_C, PH_A },   /* step3: B+ C-  霍尔 011 */
    { PH_A, PH_C, PH_B },   /* step4: A+ C-  霍尔 001 */
    { PH_A, PH_B, PH_C },   /* step5: A+ B-  霍尔 101 */
};

/* 霍尔 3bit -> step，无效状态返回 -1
 * 位定义：(HA<<2)|(HB<<1)|HC */
static const int8_t HALL2STEP[8] = {
    -1,  /* 000 无效 */
     4,  /* 001 -> A+ C- */
     2,  /* 010 -> B+ A- */
     3,  /* 011 -> B+ C- */
     0,  /* 100 -> C+ B- */
     5,  /* 101 -> A+ B- */
     1,  /* 110 -> C+ A- */
    -1,  /* 111 无效 */
};

/* ---------------- 寄存器级小工具 ---------------- */

static inline void phase_gate(uint8_t ph, uint8_t on)
{
    uint32_t mE  = (uint32_t)TIM_CCER_CC1E  << (4u * ph);
    uint32_t mNE = (uint32_t)TIM_CCER_CC1NE << (4u * ph);
    if (on) {
        TIM1->CCER |= (mE | mNE);
    } else {
        TIM1->CCER &= ~(mE | mNE);
    }
}

static inline void phase_ccr(uint8_t ph, uint16_t ccr)
{
    switch (ph) {
        case PH_A: TIM1->CCR1 = ccr; break;
        case PH_B: TIM1->CCR2 = ccr; break;
        default:   TIM1->CCR3 = ccr; break;
    }
}

static uint16_t duty_to_ccr(float duty)
{
    if (duty < 0.0f) duty = 0.0f;
    if (duty > DRV_DUTY_MAX) duty = DRV_DUTY_MAX;
    uint32_t arr = TIM1->ARR + 1u;
    uint32_t ccr = (uint32_t)(duty * (float)arr + 0.5f);
    if (ccr > TIM1->ARR) ccr = TIM1->ARR;
    return (uint16_t)ccr;
}

/* 死区：DTG[7:0] x tDTS，tDTS = 1/168MHz = 5.95ns（CKD=0） */
static uint32_t dead_time_from_ns(uint32_t ns)
{
    uint32_t tclk = HAL_RCC_GetPCLK2Freq() * 2u;      /* APB2 定时器时钟 168MHz */
    uint64_t ticks = (uint64_t)ns * (uint64_t)tclk / 1000000000ull;
    if (ticks > 127ull) ticks = 127ull;
    return (uint32_t)ticks;
}

/* ---------------- 初始化 ---------------- */

/* PE8~PE13 原本是 FSMC 数据线 D5~D10，板上同时挂着 IS62WV51216(SRAM) 和
 * TFTLCD 接口。改作 TIM1 PWM 输出后，必须保证这两颗器件的片选为高、
 * 且 NOE/NWE 不动作，否则它们可能驱动数据线，与 MCU 的推挽输出顶牛。
 * 上电复位后这些脚是浮空的，所以这里主动把它们钉到"未选中"状态。
 * （不插 LCD 时只剩板载 SRAM，片选 NE3 拉高即高阻。） */
static void fsmc_bus_guard(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();

    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;

    /* PD4 = FSMC_NOE, PD5 = FSMC_NWE，都拉高（不读不写） */
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_4 | GPIO_PIN_5, GPIO_PIN_SET);
    gpio.Pin = GPIO_PIN_4 | GPIO_PIN_5;
    HAL_GPIO_Init(GPIOD, &gpio);

    /* PG10 = FSMC_NE3(SRAM 片选), PG12 = FSMC_NE4(LCD 片选)，都拉高（不选中） */
    HAL_GPIO_WritePin(GPIOG, GPIO_PIN_10 | GPIO_PIN_12, GPIO_PIN_SET);
    gpio.Pin = GPIO_PIN_10 | GPIO_PIN_12;
    HAL_GPIO_Init(GPIOG, &gpio);
}

void DRV_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    fsmc_bus_guard();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();

    /* DRV_EN：先输出低，保证上电不使能 */
    HAL_GPIO_WritePin(DRV_EN_PORT, DRV_EN_PIN, GPIO_PIN_RESET);
    gpio.Pin   = DRV_EN_PIN;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(DRV_EN_PORT, &gpio);

    /* FAULT：板载已 4.7k 上拉到 3.3V，这里再加内部上拉做冗余 */
    gpio.Pin  = DRV_FAULT_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(DRV_FAULT_PORT, &gpio);

    /* ---- TIM1：20kHz，三相互补，带死区 ---- */
    htim1.Instance               = TIM1;
    htim1.Init.Prescaler         = 0;
    htim1.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim1.Init.Period            = (HAL_RCC_GetPCLK2Freq() * 2u) / DRV_PWM_FREQ_HZ - 1u;
    htim1.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim1.Init.RepetitionCounter = 0;
    htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(&htim1) != HAL_OK) {
        Error_Handler();
    }

    TIM_BreakDeadTimeConfigTypeDef bdt = {0};
    bdt.OffStateRunMode  = TIM_OSSR_ENABLE;     /* 通道关闭时输出强制到空闲电平 */
    bdt.OffStateIDLEMode = TIM_OSSI_ENABLE;
    bdt.LockLevel        = TIM_LOCKLEVEL_OFF;
    bdt.DeadTime         = dead_time_from_ns(DRV_DEAD_TIME_NS);
    bdt.BreakState       = TIM_BREAK_DISABLE;
    bdt.BreakPolarity    = TIM_BREAKPOLARITY_HIGH;
    bdt.AutomaticOutput  = TIM_AUTOMATICOUTPUT_DISABLE;
    if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &bdt) != HAL_OK) {
        Error_Handler();
    }

    TIM_OC_InitTypeDef oc = {0};
    oc.OCMode       = TIM_OCMODE_PWM1;
    oc.Pulse        = 0;
    oc.OCPolarity   = TIM_OCPOLARITY_HIGH;
    oc.OCNPolarity  = TIM_OCNPOLARITY_HIGH;
    oc.OCFastMode   = TIM_OCFAST_DISABLE;
    oc.OCIdleState  = TIM_OCIDLESTATE_RESET;
    oc.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    HAL_TIM_PWM_ConfigChannel(&htim1, &oc, TIM_CHANNEL_1);
    HAL_TIM_PWM_ConfigChannel(&htim1, &oc, TIM_CHANNEL_2);
    HAL_TIM_PWM_ConfigChannel(&htim1, &oc, TIM_CHANNEL_3);

    s_duty = 0.0f;
    s_ccr  = 0;
    s_step = 0;

    /* CC4 只用来定采样时刻，不接引脚。
     *
     * 位置放在 ARR-700（约周期末 88% 处），理由是低边采样：
     *   本工程是边沿对齐 + PWM1 模式，CNT > CCR 时下桥导通。
     *   CNT 走到 ARR-700 时，只要占空比 < 85%，三相下桥已经全部导通，
     *   三个 2mΩ 采样电阻同时有电流 -- 这是唯一能同时采到相电流的时刻。
     *   同时这一刻离最后一次开关边沿（CNT=CCR）至少还有 8us（85% 占空比时），
     *   振铃已经衰减，霍尔也采在这里最干净。
     *
     * 这个事件同时干两件事：
     *   1) 进 TIM1_CC 中断，先读上一轮电流结果，再启动新一轮 ADC 转换
     *      （F4 的 ADC 规则组没有 TIM1_CH4 触发源，所以在中断里写 SWSTART）
     *   2) 顺带把霍尔采一次，见 Hall_Sample() */
    TIM1->CCR4   = TIM1->ARR - DRV_SAMPLE_BACK;
    TIM1->CCMR2 |= TIM_CCMR2_OC4M_0 | TIM_CCMR2_OC4M_1;   /* PWM 模式 1，只产生事件 */
    TIM1->DIER  |= TIM_DIER_CC4IE;
    HAL_NVIC_SetPriority(TIM1_CC_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(TIM1_CC_IRQn);

    DRV_TimerStart();
    DRV_Coast();
}

/* TIM1 跑起来、MOE 打开，但三相栅极全部关闭（安全态） */
void DRV_TimerStart(void)
{
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    TIM1->CCER = 0;             /* 立刻把三相互补输出全关 */
    s_gate_on = 0;
}

/* ---------------- 使能 / 故障 ---------------- */

void DRV_Enable(void)
{
    HAL_GPIO_WritePin(DRV_EN_PORT, DRV_EN_PIN, GPIO_PIN_SET);
    s_gate_on = 1;
}

void DRV_Disable(void)
{
    DRV_Coast();                                    /* 先关管，再断使能 */
    HAL_GPIO_WritePin(DRV_EN_PORT, DRV_EN_PIN, GPIO_PIN_RESET);
    s_gate_on = 0;
}

uint8_t DRV_IsEnabled(void)
{
    return s_gate_on;
}

uint8_t DRV_IsFault(void)
{
    return (HAL_GPIO_ReadPin(DRV_FAULT_PORT, DRV_FAULT_PIN) == GPIO_PIN_RESET) ? 1u : 0u;
}

/* ---------------- 占空比 ---------------- */

/* ==========================================================================
 *  采样时刻：为什么它比噪声更要紧
 * ==========================================================================
 *
 * 当前固定采样点 t = 35.1us（ARR - 2500）。占空比 8.7% 时高边在 4.4us 就关断了，
 * 下桥从 4.4us 一直导通到 50us —— 采样点落在"续流已经衰减完"的尾部。
 *
 * 2026-12-09 17:2x 实测（300rpm、duty 8.7%）：
 *   母线电流 174mA / 占空比 8.7% = 导通期相电流约 2.0A
 *   而三相读数只有 0.116A  —— 差 17 倍，不是噪声，是采在尾巴上。
 *
 * 折算：相电感约 0.1mH，48V 下电流从 2A 衰减到 0 只要 30~40us，
 * 35.1us 已经见底。所以这个采样点只在高占空比时才采到有效值。
 *
 * 动态模式把采样点改成"高边关断后再等 guard 个计数"（CCR4 = duty + guard），
 * 这样不论占空比多少，都在电流峰值附近采，读数才是真的。
 * 代价：贴近开关沿，振铃更近，guard 不能太小（先试 250 计数 = 1.5us）。
 */
static uint16_t s_sample_guard = 0u;

void DRV_SetSampleGuard(uint16_t counts)
{
    s_sample_guard = (counts > 4000u) ? 4000u : counts;
}

uint16_t DRV_GetSampleGuard(void)
{
    return s_sample_guard;
}

void DRV_UpdateSamplePoint(void)
{
    uint32_t arr = TIM1->ARR;
    uint32_t ccr;

    if (s_sample_guard == 0u) {
        ccr = arr - DRV_SAMPLE_BACK;            /* 固定模式，与原来逐位一致 */
    } else {
        ccr = (uint32_t)s_ccr + (uint32_t)s_sample_guard;
        /* 3 路电流转换 = 3 x (28+12) = 120 周期，末尾留 40 周期余量 */
        if (ccr > (arr - 160u)) {
            ccr = arr - 160u;
        }
    }
    TIM1->CCR4 = ccr;
}

void DRV_SetDuty(float duty)
{
    if (duty < 0.0f) duty = 0.0f;
    if (duty > DRV_DUTY_MAX) duty = DRV_DUTY_MAX;
    s_duty = duty;
    s_ccr  = duty_to_ccr(duty);
    /* 只更新当前真正走 PWM 的那一相，其余两相 CCR 保持 0。
     * 注意用 s_pwm_ph 而不是 STEP_TBL[s_step].pwm：反转时两者不是同一相。 */
    phase_ccr(s_pwm_ph, s_ccr);
    /* CCR4 跟着 duty 走（固定模式下这里等价于原值，不变） */
    DRV_UpdateSamplePoint();
}

float DRV_GetDuty(void)
{
    return s_duty;
}

/* ---------------- 换相 ---------------- */

static void apply_step(uint8_t step)
{
    if (step > 5u) { DRV_Coast(); return; }

    uint8_t pwm = STEP_TBL[step].pwm;
    uint8_t low = STEP_TBL[step].low;
    uint8_t flo = STEP_TBL[step].flo;

    /* 反转 = 同一对导通相里把高边和低边对调（step k -> step k+3）。
     * 电流方向反了，产生的转矩正好反号，悬空相不变 —— 和正转完全对称。
     *
     * 之前是「镜像霍尔位 + A/B 两相互换」，两件事合起来等于只把磁场
     * 往回转了 60 度，转矩并没有反号：正转时磁场本来就超前转子约 90 度，
     * 退 60 度之后仍然超前约 30 度，电机照样正转，只是力矩角很差，
     * 相电流比正转大一个量级（2026-12-07 4.4 实测）。 */
    if (s_dir < 0) {
        uint8_t tmp = pwm; pwm = low; low = tmp;
    }

    s_step = step;
    s_pwm_ph = pwm;
    s_ccr  = duty_to_ccr(s_duty);

    /* 先写占空比，再开关栅极，避免换相瞬间出毛刺 */
    phase_ccr(pwm, s_ccr);
    phase_ccr(low, 0);
    phase_ccr(flo, 0);

    if (s_gate_on) {
        phase_gate(pwm, 1u);
        phase_gate(low, 1u);
        phase_gate(flo, 0u);
    }
}

void DRV_ApplyStep(uint8_t step)
{
    apply_step(step);
}

uint8_t DRV_GetStep(void)
{
    return s_step;
}

void DRV_SetDirection(int8_t dir)
{
    s_dir = (dir < 0) ? -1 : 1;
}

int8_t DRV_GetDirection(void)
{
    return s_dir;
}

void DRV_ApplyHall(uint8_t hall_raw)
{
    uint8_t raw = (uint8_t)(hall_raw & 0x07u);
    int8_t st = HALL2STEP[raw];
    if (st < 0) {
        DRV_Coast();        /* 霍尔状态非法（000/111）：立即关管，别赌 */
        return;
    }
    apply_step((uint8_t)st);
}

/* ---------------- 停止 ---------------- */

void DRV_Coast(void)
{
    TIM1->CCER = 0;         /* 三相互补输出全关，OSSR 保证输出低 */
}

void DRV_Brake(void)
{
    s_ccr = 0;
    phase_ccr(PH_A, 0);
    phase_ccr(PH_B, 0);
    phase_ccr(PH_C, 0);
    if (s_gate_on) {
        phase_gate(PH_A, 1u);
        phase_gate(PH_B, 1u);
        phase_gate(PH_C, 1u);
    }
}

/* ---------------- HAL 回调 ---------------- */

void HAL_TIM_PWM_MspInit(TIM_HandleTypeDef *htim)
{
    if (htim->Instance != TIM1) {
        return;
    }

    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_TIM1_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();

    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF1_TIM1;

    /* CH1/CH2/CH3    = PE9 / PE11 / PE13
     * CH1N/CH2N/CH3N = PE8 / PE10 / PE12
     * 六路都在 PE 口，且都是 TIM1 的 AF1，一次配完。
     * 选 PE 而不是 PA8~PA10+PB13~15 的理由见 bsp_pinmap.h 第 1 节。 */
    gpio.Pin = GPIO_PIN_8  | GPIO_PIN_9  | GPIO_PIN_10 |
               GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13;
    HAL_GPIO_Init(GPIOE, &gpio);
}
