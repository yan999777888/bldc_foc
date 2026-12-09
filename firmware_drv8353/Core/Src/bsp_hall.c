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

/* ---- 六扇区宽度标定 ----
 *
 * 为什么必须标：霍尔每个边沿相隔"名义 60 度"，但实际扇区宽度由霍尔片的
 * 贴装位置和磁钢分布决定。本机 450rpm 实测六个间隔
 *   4500 / 6800 / 4950 / 5000 / 6600 / 5250 us
 * max/min = 1.51，也就是最宽的扇区 78 度、最窄 45 度。
 * 按等宽 60 度插值，扇区边界处的角度误差最大 11.1 度（本机实测，见
 * host/hall_est_sim.py；理论上限 20 度）—— 这是确定性
 * 偏差，靠滤波去不掉，只能标定。
 *
 * 做法：按换相步（0~5）分别统计"在这一步停留了多久"，归一化成宽度表。
 * 标定后把 s_sector_w[] 换成实际比例、s_sector_start[] 换成累积起点角。
 * 未标定时两者分别退化为 1.0 和 k*60，行为与改造前完全一致。
 */
#define HALL_SEC_SMOOTH_SHIFT   3u      /* 一阶平滑：时间常数 8 个电周期 */
#define HALL_SEC_MIN_SAMPLES    6u      /* 每个步至少 6 个稳态样本才采信 */
#define HALL_SEC_STEADY_LO      0.85f   /* 同一步前后两次间隔之比，超出就判为变速 */
#define HALL_SEC_STEADY_HI      1.18f

static float    s_sec_avg[6];           /* 每步平均停留时间(us)，0 = 还没样本 */
static uint32_t s_sec_last[6];          /* 每步上一次的 dt(us)，用于判稳态 */
static uint16_t s_sec_n[6];             /* 每步累计样本数 */
static float    s_sector_w[6];          /* 归一化宽度，和 = 6.0 */
static float    s_sector_start[6];      /* 每步起点的电角度 0~360 */
static uint8_t  s_sector_cal;           /* 1 = 已标定 */
static uint8_t  s_sector_cnt;           /* 已攒够样本的步数 0~6 */
static volatile uint32_t s_dt_sum_prev; /* 上一个完整电周期，用来估角加速度 */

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
    s_dt_sum_prev   = 0u;
    /* 扇区宽度表必须显式初始化：静态数组默认是 0，w 全 0 时
     * Hall_GetEst 里的 pred = 0 -> 永远 valid=0，看起来像"角度估计坏了"。 */
    Hall_ResetSectorCal();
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

/* 清掉扇区标定，回到"六等宽"的保守状态。
 * Hall_Init 会调一次；运行中也可以用（比如换了电机、重新贴霍尔）。 */
void Hall_ResetSectorCal(void)
{
    __disable_irq();
    for (uint8_t k = 0u; k < 6u; k++) {
        s_sec_avg[k]      = 0.0f;
        s_sec_last[k]     = 0u;
        s_sec_n[k]        = 0u;
        s_sector_w[k]     = 1.0f;
        s_sector_start[k] = (float)k * 60.0f;
    }
    s_sector_cal = 0u;
    s_sector_cnt = 0u;
    __enable_irq();
}

/* 把一个干净间隔推进标定累加器。
 *
 * 稳态门控用"同一个步的前后两次相比"，不能用"和平均值相比"：
 * 本机最宽扇区是最窄的 1.51 倍，拿平均值当基准时宽扇区的比值恒大于
 * 1.18，会被永久排除，永远标不出来（自己把自己锁死）。
 * 同一步前后比较只反映加减速，与扇区本身宽窄无关。
 *
 * 注意：这里在中断上下文里跑（Hall_Sample -> hall_apply），
 * 6 次除法最坏 200Hz（3000rpm 每个电周期算一次），占比 0.1% 量级。 */
static void sector_cal_push(int8_t step, uint32_t dt)
{
    if (step < 0 || step > 5 || dt == 0u) {
        return;
    }

    uint8_t k = (uint8_t)step;

    if (s_sec_last[k] > 0u) {
        float r = (float)dt / (float)s_sec_last[k];
        if (r < HALL_SEC_STEADY_LO || r > HALL_SEC_STEADY_HI) {
            s_sec_last[k] = dt;         /* 还在变速，只更新基准，不采信 */
            return;
        }
    }
    s_sec_last[k] = dt;

    if (s_sec_n[k] == 0u) {
        s_sec_avg[k] = (float)dt;
        s_sec_n[k]   = 1u;
    } else {
        if (s_sec_n[k] < 0xFFFFu) {
            s_sec_n[k]++;
        }
        s_sec_avg[k] += ((float)dt - s_sec_avg[k]) / (float)(1u << HALL_SEC_SMOOTH_SHIFT);
    }

    /* 统计有多少步已经攒够样本 */
    uint8_t cnt = 0u;
    for (uint8_t j = 0u; j < 6u; j++) {
        if (s_sec_n[j] >= HALL_SEC_MIN_SAMPLES) {
            cnt++;
        }
    }
    s_sector_cnt = cnt;
    if (cnt < 6u) {
        return;
    }

    float sum = 0.0f;
    for (uint8_t j = 0u; j < 6u; j++) {
        sum += s_sec_avg[j];
    }
    if (sum <= 0.0f) {
        return;
    }

    /* 归一化：宽度和固定为 6.0，这样"平均扇区 = 60 度"的关系不变，
     * 后面 pred = 总周期/6 x w[step] 才成立。顺手算累积起点角。 */
    float acc = 0.0f;
    for (uint8_t j = 0u; j < 6u; j++) {
        s_sector_w[j]     = 6.0f * s_sec_avg[j] / sum;
        s_sector_start[j] = acc;
        acc += 60.0f * s_sector_w[j];
    }
    s_sector_cal = 1u;
}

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
        /* ---- 角度估计自检：用"本扇区"的预测时长比 ----
         * 改造前拿"6 间隔平均值"当预测值，但本机最宽扇区比最窄的长 51%：
         * 窄扇区永远算负偏差、宽扇区永远算正偏差，err 里混着一个与转速
         * 无关的固定分量，看起来像"外推不准"，实际是基准选错了。
         * 乘上 w[step] 之后，err 才真正反映"预测准不准"。
         * 此时 s_hall.step 还没被下面的赋值改掉，正是刚结束的那个扇区。 */
        if (s_hall.step >= 0 && s_dt_sum > 0u) {
            float pred_k = (float)s_dt_sum * (1.0f / 6.0f) * s_sector_w[s_hall.step];
            if (pred_k > 0.0f) {
                float f = ((float)dt / pred_k - 1.0f) * 60000.0f;
                if (f >  60000.0f) f =  60000.0f;
                if (f < -60000.0f) f = -60000.0f;
                s_est_err_q = (int32_t)f;
                if (f < 0.0f) f = -f;
                if ((uint32_t)f > s_est_err_max_q) s_est_err_max_q = (uint32_t)f;
            }
        }

        /* 推进六扇区宽度标定（喂进去的就是刚结束那一步的停留时间） */
        sector_cal_push(s_hall.step, dt);

        /* 一阶平滑，抑制单周期抖动（只给诊断和电频率用，转速走下面的 6 边沿累加） */
        if (s_hall.period_us == 0u) {
            s_hall.period_us = dt;
        } else {
            s_hall.period_us = (s_hall.period_us * 3u + dt) / 4u;
        }

        /* 环形累加最近 6 个间隔。满了以后每来一个新间隔，
         * 加新的、减掉最老的，O(1) 更新，不做除法。 */
        uint32_t sum_before  = s_dt_sum;      /* 加新间隔之前的电周期，算角加速度用 */
        uint8_t  fill_before = s_dt_fill;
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
        /* 只在窗口已满时记：fill<6 时 sum_before 是部分和，当电周期用会偏小 */
        if (fill_before >= HALL_CYCLE_N) {
            s_dt_sum_prev = sum_before;
        }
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
    uint32_t cyc, since, ref;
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
        /* 用"已经收到的这几个间隔的平均"折算一个电周期，而不是只看最后一个
         * 间隔（s_hall.period_us）。
         *
         * 单间隔估计对这台电机误差达 +-20%：6 个间隔在 450rpm 是
         * 4500/6800/4950/5000/6600/5250，最长比最短长 51%。起转时正好先碰到
         * 哪一段就报哪个值，遥测上就是一个 M 形的假波动
         * （2026-12-09 16:44 的 4.2as：读数 1.8 -> 193.6 -> 236.9 -> 187.3，
         *   而 pos 增量对应的是 100 -> 250 -> 200 -> 150）。
         *
         * 用平均：fill=1 时等价于原来；fill=4 时已经能消掉大部分不对称。
         * 这段时间速度环是纯电压模式（P/I 都冻结），所以只影响显示与就绪判断。 */
        uint32_t n = s_dt_fill;
        uint32_t p;
        if (n == 0u || s_dt_sum == 0u) return 0.0f;
        p = s_dt_sum / n * HALL_CYCLE_N;
        if (p < 150u) return 0.0f;
        return 60000000.0f / ((float)p * (float)pole_pairs);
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
     * 于是改成拿“窗口里最长的那个间隔”当基准 —— 这一步是对的，保留。
     * 但当时的门槛取 1.25x，对这台电机仍然太低，见下面那一段的说明。 */
    __disable_irq();
    ref = s_dt_last;
    for (i = 0u; i < HALL_CYCLE_N; i++) {
        if (s_dt[i] > ref) ref = s_dt[i];
    }
    __enable_irq();

    /* ---- 门槛必须按"真的少一个边沿"来定，不能按"间隔不均匀"来定 ----
     *
     * 原来是 since > ref * 1.25。这个 1.25 来自"霍尔贴装误差 ±1~2 度电气角
     * -> 间隔 60±4 度"的估算，但实测这台电机根本不是这个量级：
     *
     *   450rpm 稳态 dt = 4500/6800/4950/5000/6600/5250 us   max/min = 1.51
     *   200rpm 等比放大 = 10125/15300/11138/11250/14850/11813
     *
     * 也就是说每转过一个电周期，比平均值长 20%~35% 的间隔是常态。
     * 用 1.25x 判定，长间隔里 since 必然越过门槛，cyc 被凭空加大，
     * 转速读数被周期性压低 15%~20%，然后恢复 —— 在 20~50Hz 遥测上看起来
     * 就是"抖"，但在固件看来周期是连续的。
     *
     * 2026-12-09 12:40 的 4.2b 就是这个证据：
     *   rpm 451.8 -> 393.5 -> 387.4 -> 453.1
     *   而同一批 pos 增量全程 +9/50ms（= 450.0rpm），转子一点没掉速。
     *
     * 改成 2.0x：只有真的整整少了一个边沿（since 约等于两个间隔）才接管。
     * 停转时 since 会一直增长，仍然会触发，行为不变；正常不对称不再误判。 */
    if (since > (ref << 1)) {
        cyc += (since - ref);
    }

    /* 一个电周期短于 900us（6 x 150us，>1.1 万转）一定是干扰 */
    if (cyc < 900u) return 0.0f;

    /* 一个电周期 = 1/极对数 圈 -> rpm = 60e6 / (cyc_us x 极对数) */
    rpm = 60000000.0f / ((float)cyc * (float)pole_pairs);

    /* ---- 删掉的"基于 since 的转速上界"（2026-12-09）----
     *
     * 原来这里还有一段：
     *     if (last > 0 && since > last*1.25) {
     *         bound = 60e6/(since*6*P);
     *         if (bound < rpm) rpm = bound;
     *     }
     * 它的物理依据是"if 转子已经 since 没出边沿，速度不可能超过 60e6/(since*6P)"，
     * 这个不等式只在**六个间隔相等**时成立。本电机不相等（max/min=1.51），
     * 于是每个长间隔里 bound 都算出一个偏低的假上界，硬把读数压下去：
     *   450rpm、since=6800us -> bound = 60e6/(6800*24) = 368rpm
     * 而当时真实转速 450。读数从 451 掉到 387，却和 pos 增量完全矛盾。
     *
     * 结论：这个上界对间隔不均匀的霍尔安装不成立，删掉。
     * 停转/真丢边沿由上面 2.0x 的 cyc 补偿负责，那条是不会误伤的。 */

    return rpm;
}


float Hall_GetElecAngleDeg(void)
{
    int8_t st = s_hall.step;
    if (st < 0) return 0.0f;
    return (float)st * 60.0f;
}

/* ==========================================================================
 *  电角度估计：扇区宽度标定 + 加速度补偿 + 斜率限制外推
 * ==========================================================================
 *
 * 三个改动各自解决一个具体问题，都有实测依据：
 *
 *  ① 扇区宽度标定  —— 解决"按等宽 60 度插值"的系统误差。
 *     本机实测六段间隔 4500/6800/4950/5000/6600/5250 us（450rpm），
 *     max/min = 1.51，对应最宽 78 度、最窄 45 度。等宽假设下扇区内
 *     角度误差最大 11.1 度（host/hall_est_sim.py 实测），是确定性的，
 *     滤波去不掉。
 *
 *  ② 加速度补偿    —— 解决加减速时的滞后。
 *     用相邻两个电周期的长度变化估 dT/dt，把预测时长按 since 一阶修正。
 *
 *  ③ 斜率限制外推  —— 解决"since 一过预测值就判无效"。
 *     改造前只要预测值偏短一点点就掉帧，退回整数 count；等下一条边沿
 *     到来时，那个"半个扇区的跳变"被记成外推偏差，err_max 就长期打满
 *     60 度。现在外推钳在扇区边界（frac<=1），只有超过 1.6 倍预测时长
 *     才认为真的该来没来。
 *
 * 未标定时 s_sector_w[] 全为 1.0、s_sector_start[k] = k*60，
 * ①②③ 退化成"等宽 + 无补偿 + 放宽到 1.6 倍"，与改造前兼容。
 */
void Hall_GetEst(hall_est_t *out)
{
    uint32_t since, sum, sum_prev;
    int32_t  c;
    int8_t   d, st;
    uint8_t  fill, cal, k;
    float    w[6], start[6];

    if (out == 0) return;

    /* 一次原子快照。这个函数会被 1kHz 任务和 1Hz 打印同时调用，
     * 而 hall_apply 在 TIM1_CC 中断里改这些量；分几次读会拿到
     * 不一致的组合（新的 step 配旧的 since）。 */
    __disable_irq();
    c        = s_hall.count;
    d        = s_hall.dir;
    st       = s_hall.step;
    sum      = s_dt_sum;
    sum_prev = s_dt_sum_prev;
    fill     = s_dt_fill;
    cal      = s_sector_cal;
    for (k = 0u; k < 6u; k++) {
        w[k]     = s_sector_w[k];
        start[k] = s_sector_start[k];
    }
    since = TIME_Micros() - s_hall.last_us;
    out->err_deg     = (float)s_est_err_q / 1000.0f;
    out->err_max_deg = (float)s_est_err_max_q / 1000.0f;
    __enable_irq();

    out->count      = c;
    out->valid      = 0u;
    out->frac_deg   = 0.0f;
    out->pos_f      = (float)c;
    out->sector_cal = cal;
    for (k = 0u; k < 6u; k++) {
        out->sector_w[k] = w[k];
    }
    out->elec_deg   = (st >= 0) ? start[st] : 0.0f;

    if (st < 0 || d == 0 || fill < HALL_CYCLE_N || sum == 0u) {
        return;
    }

    /* 本扇区预测时长 = 平均扇区时长(总周期/6) x 归一化宽度 */
    float pred = (float)sum * (1.0f / 6.0f) * w[st];
    if (pred < 1.0f) {
        return;
    }

    /* 加速度补偿：d(平均扇区时长)/dt = (sum - sum_prev) / sum^2  [us/us]
     * 乘 since 得到本扇区被压缩（加速时为负）或拉长（减速时为正）的量。
     * 限幅 +-2e-5/us：300rpm 下走到扇区末尾最多修正 +-10%，
     * 再大就不属于"变速"而属于"换了工况"，一阶模型本来也不成立。 */
    float a = 0.0f;
    if (sum_prev > 0u) {
        a = ((float)sum - (float)sum_prev) / ((float)sum * (float)sum);
        if (a >  2.0e-5f) a =  2.0e-5f;
        if (a < -2.0e-5f) a = -2.0e-5f;
    }
    float pred_eff = pred * (1.0f + a * (float)since);
    if (pred_eff < 1.0f) pred_eff = 1.0f;

    /* 超过 1.6 倍预测时长：该来的边沿一直没来（真停转 / 真丢边沿），
     * 继续外推会让位置凭空多走一格，这时退回整数 count 更安全。 */
    if ((float)since > pred_eff * 1.6f) {
        return;
    }

    float frac = (float)since / pred_eff;
    if (frac > 1.0f) frac = 1.0f;   /* 钳在扇区边界，不越过下一条边沿 */

    out->valid    = 1u;
    /* 本扇区实际宽度 = 60 x w[st]（未标定时 w=1，就是原来那个 0~60） */
    out->frac_deg = frac * 60.0f * w[st];
    out->pos_f    = (float)c + (float)d * frac;

    /* ---- 绝对电角度：方向不同，起点不同 ----
     *
     * 换相步 st 的"状态区间"是固定的物理扇区，无论从哪边走进去，
     * 停在这个状态里的时间都一样 —— 所以上面的标定与方向无关。
     * 但"进入这个状态时的角度"不一样：
     *
     *   正转：从 st-1 进来，起点 = start[st]，随时间走 +frac*w
     *   反转：从 st+1 退进来，起点 = start[st+1]，随时间走 -frac*w
     *
     * 不区分方向的话，反转时电角度会差一整个扇区（45~78 度），
     * FOC 的 Park 变换直接失效。
     */
    if (d > 0) {
        out->elec_deg = start[st] + frac * 60.0f * w[st];
    } else {
        uint8_t nx = (uint8_t)((st + 1) % 6);
        out->elec_deg = start[nx] - frac * 60.0f * w[st];
    }
    /* 归一化到 [0, 360)。用 while 而不是 if：frac 在 1.0 附近时
     * 反转分支可能一次减出两个周期（step=0 且 start[1] 很小）。 */
    while (out->elec_deg >= 360.0f) out->elec_deg -= 360.0f;
    while (out->elec_deg <    0.0f) out->elec_deg += 360.0f;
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
    out->sector_cal = s_sector_cal;
    out->sector_cnt = s_sector_cnt;
    for (i = 0u; i < 6u; i++) {
        out->sector_w[i]     = s_sector_w[i];
        out->sector_start[i] = s_sector_start[i];
    }
    __enable_irq();

    out->live = Hall_ReadRaw();

    out->valid       = valid;
    out->gate_period = (p < 150u) ? 1u : 0u;
    out->gate_valid  = (valid == 0u) ? 1u : 0u;
    out->gate_stall  = (out->since_edge_ms > 300u) ? 1u : 0u;
    out->stalled     = Hall_IsStalled(300u);
    out->rpm         = 0.0f;      /* 由调用方按自己的极对数再算一次 */
}
