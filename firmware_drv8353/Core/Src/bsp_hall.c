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

/* ---- 测速用：最近 6 个被接受的边沿间隔 ----
 *
 * 一个完整电周期正好是 6 个边沿。累加 6 个间隔再算转速，而不是用单个间隔：
 * 霍尔片贴装误差（±1~2 度）和转子偏心会让"每个边沿间隔"带着一个
 * 每转 6 次的系统性纹波 —— 150rpm 时一个边沿 16.7ms，这点纹波直接变成
 * 转速读数的抖动，速度环跟着抽，表现为电机一下动一下停。
 * 正好累加 6 个间隔，纹波完整抵消；代价只是 2.5 个间隔的群延迟，
 * 和原来一阶平滑（3 个间隔）相当，没有变差。 */
#define HALL_CYCLE_N   6u
static volatile uint32_t    s_dt[HALL_CYCLE_N];
static volatile uint32_t    s_dt_sum;           /* 6 个间隔之和 = 一个电周期 */
static volatile uint32_t    s_dt_last;          /* 最近一个间隔 */
static volatile uint8_t     s_dt_idx;
static volatile uint8_t     s_dt_fill;          /* 已经攒了几个间隔 */
static volatile uint8_t     s_dt_dirty;         /* 1 = 上一拍被毛刺打断，下一个 dt 是脏的 */
static volatile uint32_t    s_pred_us;        /* 角度估计用的间隔预测值，上一个边沿时更新 */
static volatile int32_t     s_est_err_q;      /* 最近一次边沿处外推的偏差，单位 1/1000 度电角度 */
static volatile uint32_t    s_est_err_max_q;  /* 运行以来 |偏差| 的最大值 */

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
    s_pred_us       = 0u;
    s_est_err_q     = 0;
    s_est_err_max_q = 0u;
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
        /* 000 / 111：线序错误或某根霍尔断线，不动计数器。
         * 这里同样丢了一条边沿：下一条合法边沿的 dt 会把这段空窗包进去，
         * 所以测速窗口也要作废（见 s_dt_dirty 的说明）。
         * step 置 -1 是为了让下一条合法状态能被无条件接受，这一行必须保留。 */
        s_hall.raw   = raw;
        s_hall.step  = -1;
        s_dt_sum     = 0u;
        s_dt_last    = 0u;
        s_dt_idx     = 0u;
        s_dt_fill    = 0u;
        s_dt_dirty   = 1u;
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
            /* 跳两格以上：霍尔毛刺。
             * 这一拍什么都不更新，只把测速窗口作废。三个理由：
             *  1) 不更新时间基准 -> 下一条真边沿的 dt 被拉长约一个边沿周期，
             *     6 个间隔就覆盖了 7 个真实间隔，转速读数偏低 6/7
             *     （2026-12-09 实测 450rpm 读到 373，-17%；同一段 pos 增量
             *      全程正常、平均转速 458rpm，说明电机没掉速，是读数错了）。
             *  2) 更新 s_hall.step -> 下一条真边沿的 diff 拿毛刺值当参考，
             *     可能被判成"反转"（count--），也可能继续被判成跳两格。
             *  3) 更新 s_hall.raw -> 如果毛刺值恰好等于下一条真边沿的原始码，
             *     Hall_Sample 会当成"状态没变"，那条真边沿永远不会被计数
             *     （真丢边沿，位置永久差 1 count）。
             * 换相这一步本来就不做：宁可晚一个周期换相，也不能换错。 */
            s_dt_sum   = 0u;
            s_dt_last  = 0u;
            s_dt_idx   = 0u;
            s_dt_fill  = 0u;
            s_dt_dirty = 1u;        /* 下一条真边沿的 dt 是脏的，不进窗口 */
            return;
        }
    }

    /* s_dt_dirty=1：上一拍刚被毛刺打断，这一拍的 dt 把毛刺那段空窗也包进去了，
     * 是脏的，不能进 6 边沿窗口（进去就等于 6 个间隔覆盖了 7 个真实间隔，
     * 转速读数偏低 6/7）。这一拍只用来更新时间基准，什么统计都不算。
     * 跳过它之后，窗口里是接下来 6 个干净间隔，正好一个电周期。
     * 窗口空着的时候 Hall_GetSpeedRpm 会退回单间隔估计，读数无偏、只是抖一点。 */
    if (s_dt_dirty) {
        s_dt_dirty = 0u;
    } else {
        /* ---- 角度估计的自检 ----
         * 上一个边沿之后一直按 s_pred_us 外推位置；现在边沿真的来了，实际间隔是 dt，
         * 两者之差就是外推偏了多少（换算成电角度）。只统计被接受的边沿
         * （毛刺在上面已经 return 掉了）。偏差钳在 ±60 度以内，避免停转后
         * 几百毫秒的 dt 算出一个天文数字。 */
        if (s_pred_us > 0u) {
            float f = ((float)dt / (float)s_pred_us - 1.0f) * 60000.0f;
            if (f >  60000.0f) f =  60000.0f;
            if (f < -60000.0f) f = -60000.0f;
            s_est_err_q = (int32_t)f;
            if (f < 0.0f) f = -f;
            if ((uint32_t)f > s_est_err_max_q) s_est_err_max_q = (uint32_t)f;
        }

        /* 一阶平滑，抑制单周期抖动（只给诊断和电频率用，转速走下面的 6 边沿累加） */
        if (s_hall.period_us == 0u) {
            s_hall.period_us = dt;
        } else {
            s_hall.period_us = (s_hall.period_us * 3u + dt) / 4u;
        }

        /* 环形累加最近 6 个间隔。满了以后每来一个新间隔，
         * 加新的、减掉最老的，O(1) 更新，不做除法。 */
        if (s_dt_fill < HALL_CYCLE_N) {
            s_dt[s_dt_fill] = dt;
            s_dt_sum += dt;
            s_dt_fill++;
        } else {
            s_dt_sum += dt - s_dt[s_dt_idx];
            s_dt[s_dt_idx] = dt;
            s_dt_idx = (uint8_t)((s_dt_idx + 1u) % HALL_CYCLE_N);
        }
        s_dt_last = dt;
    }
    /* 下一个边沿的间隔预测值：攒够 6 个就用 6 边沿平均（和测速同一口径），
     * 不够就退回一阶平滑后的单间隔。 */
    s_pred_us = (s_dt_fill >= HALL_CYCLE_N) ? (s_dt_sum / HALL_CYCLE_N) : s_hall.period_us;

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
    uint32_t cyc, since, ref, last;
    uint8_t  i;
    float    rpm;

    if (pole_pairs == 0u) return 0.0f;

    /* ---- 300ms 没有新边沿 = 已停转 ----
     *
     * 顺便把 6 边沿累加器清掉：停转期间记下来的那几个间隔都是"几百毫秒"
     * 量级的旧值。不清的话电机重新转起来之后，还要再等 6 个边沿
     * （150rpm 约 100ms）转速读数才恢复正常，这段时间速度环一直以为
     * 电机很慢，占空比会多给。 */
    if (Hall_IsStalled(300u)) {
        __disable_irq();
        s_dt_sum  = 0u;
        s_dt_last = 0u;
        s_dt_idx  = 0u;
        s_dt_fill = 0u;
        __enable_irq();
        return 0.0f;
    }

    /* ---- 还没攒够一个电周期：退回单边沿估计 ----
     * 起步头 6 个边沿（150rpm 时约 100ms）没有完整电周期可用，
     * 用一阶平滑后的单间隔顶一下，保证起转阶段速度环有读数。 */
    if (s_dt_fill < HALL_CYCLE_N) {
        uint32_t p = s_hall.period_us;
        if (p < 150u) return 0.0f;
        since = TIME_Micros() - s_hall.last_us;
        if (since > p + (p >> 2)) p = since;
        return 60000000.0f / ((float)p * 6.0f * (float)pole_pairs);
    }

    cyc   = s_dt_sum;                    /* 最近 6 个间隔之和 = 一个电周期 */
    since = TIME_Micros() - s_hall.last_us;

    /* ---- 缺边沿时不能让旧周期一直有效 ----
     *
     * 原来只靠 Hall_IsStalled(300) 兜底：边沿一停，周期就冻结在最后一个值上，
     * 转速跟着冻结整整 300ms。速度环在这 300ms 里一直按“电机还在高速”算，
     * 把占空比压到 0 —— 占空比 0 = 两个导通相都只走下桥 = 能耗制动，
     * 电机被直接刹停，然后 rpm 跳 0 再起转。
     *
     * 2026-12-05 16:17 的 4.2a 原始帧就是这个现场：102632ms 起 duty=0.000、
     * pos 冻结在 894、hall 冻结在 1，而 rpm 冻结在 257.4 连续 15 帧（300ms）。
     *
     * 所以缺边沿时要把“正在进行的这一段”按实际经过的时间算进去，转速按 1/t
     * 自然往下掉，速度环才能及时把占空比加回来。
     *
     * 2026-12-07 15:08 的 4.1 原始帧证明“稳态下 since 始终小于 last”这个假设
     * 是错的：pos 每帧恒定 +6 count（真实转速 300.0rpm 一点没掉），rpm 读数却
     * 从 301 一路滑到 282，1.4 秒后才跳回 301。原因是霍尔片贴装误差让一个电周期
     * 内的 6 个间隔并不相等，而 300rpm 下 20Hz 遥测的一帧（50ms）正好是 6 个边沿，
     * 采样相位被锁死在“当前这段比上一段长”的位置上，since > last 长期成立，
     * cyc 被凭空加大约 3ms（6%）。速度环 1kHz 采样跨所有相位、平均下来几乎不受
     * 影响，但读数本身骗人：4.1 报出标准差 5.7、4.2b 报出 7.2，全是假的。
     *
     * 改成拿“窗口里最长的那个间隔”当基准，还要再超出 25% 才算真的缺边沿。
     * since 不可能超过当前这段间隔本身，所以正常不均匀的间隔不会再触发；
     * 真丢边沿或停转时 since 会一直增长，行为和原来一样。 */
    __disable_irq();
    last = s_dt_last;
    ref  = s_dt_last;
    for (i = 0u; i < HALL_CYCLE_N; i++) {
        if (s_dt[i] > ref) ref = s_dt[i];
    }
    __enable_irq();

    if (since > ref + (ref >> 2)) {
        cyc += (since - ref);
    }

    /* 一个电周期短于 900us（6 x 150us，>1.1 万转）一定是干扰 */
    if (cyc < 900u) return 0.0f;

    /* 一个电周期 = 1/极对数 圈 -> rpm = 60e6 / (cyc_us x 极对数) */
    rpm = 60000000.0f / ((float)cyc * (float)pole_pairs);

    /* ---- 停转/减速时读数必须跟着 since 往下掉 ----
     *
     * 上面的补偿拿"窗口里最长的那个间隔"当基准，稳态下不会误触发（这是
     * 2026-12-07 修 4.1 读数偏低时改的），但它有个死角：一旦窗口里还留着
     * 一个跨过卡顿的长间隔，ref 就被抬到几百毫秒，门槛 ref*1.25 超过
     * Hall_IsStalled(300) 的 300ms —— 补偿永远等不到触发，读数冻结整整
     * 300ms 然后直接跳 0。
     *
     * 2026-12-08 18:52 的 6.1 原始帧就是这个现场：pos=22 冻结 350ms，
     * rpm 读数一动不动停在 29.1 连续 6 帧。位置环在 aperr=2 时 vcmd 正好
     * 落在 20rpm 下限上，verr = 20 - 29.1 < 0，占空比被积分项抽到 0，转子
     * 被刹停；读数跳 0 后 verr 转正，转子从静止起步连走 2 个 count，
     * 带着 17~50rpm 撞上目标边沿 —— 这就是肉眼看到的"稍微过转一点点"。
     *
     * 物理上更紧的上界：转子已经 since 没出过边沿，它的速度就不可能超过
     * "每个边沿 since"。稳态下 since 不会超过当前这段间隔，而相邻间隔比
     * 最大约 1.14（霍尔贴装误差 ±1~2 度电气角 -> 间隔 60±4 度），
     * 所以 since > last*1.25 这个门槛在稳态下永远不成立，读数一个数都不变；
     * 只有真的慢下来才接管，而且它是上界，不会把速度读得比实际更低。
     *
     * 和上面 s_dt_fill < HALL_CYCLE_N 那个分支是同一个思路
     * （if (since > p + (p>>2)) p = since;），这里只是让 6 边沿分支对齐。 */
    if (last > 0u && since > last + (last >> 2)) {
        float bound = 60000000.0f / ((float)since * 6.0f * (float)pole_pairs);
        if (bound < rpm) rpm = bound;
    }
    return rpm;
}


float Hall_GetElecAngleDeg(void)
{
    int8_t st = s_hall.step;
    if (st < 0) return 0.0f;
    return (float)st * 60.0f;
}

void Hall_GetEst(hall_est_t *out)
{
    uint32_t since, pred;
    int32_t  c;
    int8_t   d;

    if (out == 0) return;

    __disable_irq();
    c     = s_hall.count;
    d     = s_hall.dir;
    pred  = s_pred_us;
    since = TIME_Micros() - s_hall.last_us;
    out->err_deg     = (float)s_est_err_q / 1000.0f;
    out->err_max_deg = (float)s_est_err_max_q / 1000.0f;
    __enable_irq();

    out->count    = c;
    out->valid    = 0u;
    out->frac_deg = 0.0f;
    out->pos_f    = (float)c;

    /* 只有“边沿还没到、方向已知、预测间隔有效”时外推才有意义。
     * since >= pred 说明边沿该来没来（停转或丢边沿），这时外推会一路跑到 1，
     * 位置读数凭空多出 1 个 count —— 直接判无效，退回整数 count。 */
    if (pred == 0u || d == 0) return;
    if (since >= pred) return;

    out->valid    = 1u;
    out->frac_deg = (float)since * 60.0f / (float)pred;
    out->pos_f    = (float)c + (float)d * ((float)since / (float)pred);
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
    /* 6 边沿累加器也要清：不清的话复位后第一次读转速会拿上一个电周期
     * 的旧值去配新的 since，算出来的转速完全没有意义。 */
    s_dt_sum   = 0u;
    s_dt_last  = 0u;
    s_dt_idx   = 0u;
    s_dt_fill  = 0u;
    s_dt_dirty = 0u;
    s_pred_us       = 0u;
    s_est_err_q     = 0;
    s_est_err_max_q = 0u;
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

/* 转速读数是否可信，见头文件说明。只读，不加锁（三个量都是 32 位对齐）。 */
uint8_t Hall_SpeedReady(void)
{
    if (!s_hall.valid) return 0u;
    if (s_dt_fill < HALL_CYCLE_N) return 0u;
    return Hall_IsStalled(300u) ? 0u : 1u;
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
    uint8_t  i;

    __disable_irq();
    p        = s_hall.period_us;
    valid    = s_hall.valid;
    out->raw       = s_hall.raw;
    out->step      = s_hall.step;
    out->dir       = s_hall.dir;
    out->count     = s_hall.count;
    out->edges     = s_hall.edges;
    out->period_us = p;
    out->cycle_us  = s_dt_sum;      /* 6 边沿累加值，转速实际用的是它 */
    out->cycle_fill = s_dt_fill;
    out->since_edge_ms = (uint32_t)(HAL_GetTick() - s_last_change_ms);
    for (i = 0u; i < HALL_CYCLE_N; i++) {
        out->dt[i] = s_dt[i];
    }
    out->since_us = TIME_Micros() - s_hall.last_us;
    __enable_irq();

    out->live = Hall_ReadRaw();

    out->valid       = valid;
    out->gate_period = (p < 150u) ? 1u : 0u;
    out->gate_valid  = (valid == 0u) ? 1u : 0u;
    out->gate_stall  = (out->since_edge_ms > 300u) ? 1u : 0u;
    out->stalled     = Hall_IsStalled(300u);
    out->rpm         = 0.0f;      /* 由调用方按自己的极对数再算一次 */
}
