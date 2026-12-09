/**
  ******************************************************************************
  * @file    main.c
  * @brief   探索者 STM32F407 + POWER_DRV8353HR_V1 初步驱动
  *
  * 功能：
  *   1) 上电自检：FAULT / 母线电压 / NTC / 三相电流零点
  *   2) KEY0 -> 开环六步（不依赖霍尔，先验证功率级接线）
  *   3) KEY1 -> 霍尔闭环六步（验证霍尔线序与换相表）
  *   4) KEY2 -> 停机
  *   5) 1Hz 打印母线电压/电流/温度/三相电流/霍尔状态/转速
  *   6) 软件保护：过流、过压、欠压、过温、FAULT
  *
  * 注意：本文件不调用 CubeMX 生成的 MX_GPIO_Init，外设全部由 bsp_*.c 初始化。
  ******************************************************************************
  */

#include "main.h"
#include "bsp_pinmap.h"
#include "bsp_time.h"

#include "bsp_hall.h"
#include "bsp_drv8353.h"
#include "bsp_adc.h"
#include "bsp_uart.h"
#include "bsp_proto.h"
#include "bsp_ctrl.h"

#include <stdio.h>
#include <math.h>
#include <stdlib.h>

/* ==========================================================================
 *                              可调参数
 * ========================================================================== */

/* 固件版本，只用于上位机核对"烧进去的到底是哪一版"，改动控制逻辑时手动加一 */
#define FW_VER                  "3.1"

/* ★电机极对数：断电手转一圈，数霍尔完整循环几次（100->110->...->101->100）。
 * Z5BLD500-48GU-30S 实测：手转一圈 E=24 个边沿 -> 24/6 = 4 极对（8 极）。 */
#define MOTOR_POLE_PAIRS        4u

/* 母线电压窗口（按 48V 系统设）。
 *
 * 电机 Z5BLD500-48GU-30S 额定 48V，功率板标称可到 60V：
 *   欠压 30V = 额定的 62%，过压 56V = 额的 117%。
 * 过压这一侧必须留足余量 —— 48V 开关电源空载常到 48~50V，电机回馈还会再顶一点。
 *
 * 历史坑（2026-12-09）：这几个值原来是按 12.6V(3S) 台架电池设的
 * （MIN=10 / MAX=30）。换 48V 后 MAX 忘了改，于是 task_1ms 每次都判
 * "母线过压" 立刻 motor_stop —— 现象就是电机一点都转不了，
 * 而自检又只打一行警告，很容易被当成"代码没跑起来"。 */
#define VBUS_MIN_V              30.0f
#define VBUS_MAX_V              56.0f
#define IBUS_MAX_A              22.0f   /* 板子标称 26A，留余量 */
#define IPHASE_MAX_A            20.0f   /* 单相电流上限，防堵转烧绕组 */

/* 保护阈值必须随实测噪声自适应，否则纯噪声就能误停机。
 *
 * 硬保护（20kHz 单拍瞬时）：短路电流上升极快，不能吃滤波延迟，
 *   阈值 = max(标称, 8*sigma_raw)。sigma 5~6A 时抬到 40~49A。
 *
 * 软保护：不能用"峰值保持"。实测本板噪声是差模耦合（IA vs IC r=-0.88），
 *   相邻采样相关，8 点滑动平均压不下去（对白噪声才按 1/sqrt(8) 衰减）。
 *   结果是噪声峰峰值 15.2A + 换相瞬态就能越过 20A 阈值，
 *   而此时真电流只有 0.8A（IBUS 0.14A / duty 18%）-- 纯误动作。
 *   改成"连续 OC_SOFT_HOLD_MS 毫秒超限才停机"：
 *   噪声尖峰是孤立的，凑不满连续窗口；真实堵转/过流是持续的，10ms 内切断。
 *   阈值 = max(标称, 1.5*实测峰峰值)，用峰峰值而不是 sigma 推算。 */
#define OC_HARD_NOISE_K         8.0f    /* 硬阈值 = max(标称, 8*sigma_raw) */
#define OC_SOFT_PP_K            1.5f    /* 软阈值 = max(标称, 1.5*峰峰值) */
#define OC_SOFT_HOLD_MS         10u     /* 连续超限多少毫秒才判堵转 */
#define OC_HARD_LIMIT_A         80.0f   /* 硬阈值上限：超过说明噪声大到没法用 */
#define OC_SOFT_LIMIT_A         45.0f   /* 软阈值上限 */
#define TEMP_MAX_C              85.0f

#define DUTY_TARGET_OL          0.08f   /* 开环演示占空比，见下方说明 */
#define DUTY_TARGET_HALL        0.15f   /* 霍尔闭环演示占空比 */
#define DUTY_RAMP_PER_MS        0.001f  /* 软起动：每毫秒加 0.001 */

/* 为什么开环只给 8%：24V/3000rpm 的 500W 电机在 2Hz 时反电动势只有 0.14V，
 * 占空比给多少，电压几乎全砸在绕组电阻上（约 0.35Ω）：
 *   duty=20% -> 4.8V / 0.35Ω ≈ 13A，接近堵转电流，全部变成绕组发热
 *   duty= 8% -> 1.9V / 0.35Ω ≈  5A，空载起转够用，也不至于烧
 * 实际控制要靠霍尔闭环 + 限流，不能靠固定占空比硬顶。 */

#define OL_ELEC_HZ_START        2.0f    /* 开环起始电频率 */
#define OL_ELEC_HZ_END          15.0f   /* 开环最高电频率 */
#define OL_ELEC_HZ_STEP         0.5f    /* 每 500ms 加多少 */

/* 速度环（仅霍尔闭环模式）。先给保守值，实测再调。 */
#define SPEED_TARGET_RPM        300.0f  /* 目标转速 */
/* KP 0.0008 -> 0.0005（2026-12-09）。
 * 加了前馈之后，稳态占空比由前馈承担，P 只负责扰动和加速段；
 * 原来的 0.0008 是按"P 自己撑起全部稳态占空比"整定的，现在会重复出力。
 * 48V 下 300rpm 需要 0.085 占空比，而 P 在 err=300 时单独就给 0.12，
 * 是需求量的 1.4 倍 —— 这就是起转冲高的来源。降到 0.0005 后约 1.1 倍。 */
#define SPEED_KP                0.0005f
/* 积分增益按"测量延迟"重算（2026-12-09）。
 *
 * 速度反馈用的是 6 边沿窗口，相当于一个纯延迟环节：
 *   θ ≈ 2.5 x 单个边沿间隔 = 2.5 x 60e6/(rpm x 6 x 4)
 *   150rpm -> 42ms    200rpm -> 31ms    450rpm -> 14ms
 *
 * PI 的积分时间 Ti = Kp/Ki 必须显著大于 θ，工程上取 3~5θ，
 * 否则积分会把延迟造成的相位滞后继续放大，表现为低速段"一抽一抽"。
 * 取 Ti ≈ 4θ（按 200rpm 的 31ms 算 -> 125ms）：
 *
 *   Kp_eff = SPEED_KP x k x kv = 0.0005 x 0.667 x 0.5 = 1.67e-4
 *   Ki     = Kp_eff / Ti = 1.67e-4 / 125ms ≈ 1.3e-6
 *
 * 原来 0.00003（k/kv 折算后 1e-5）对应 Ti≈17ms，比 θ 还小一半，
 * 这就是低速抖动的主要来源 —— 不是"增益不够"，是积分太快。
 * 稳态占空比现在由前馈承担，积分只做慢修正，放慢不影响精度。 */
#define SPEED_KI                0.000006f
#define SPEED_REF_RAMP_RPM_PER_MS 1.0f   /* 目标转速斜坡：每毫秒最多变这么多 rpm */
/* 速度环占空比硬上限 0.68。
 * 不是拍脑袋：DRV_SAMPLE_BACK=2500 决定了采样点在 t=35.1us，而上桥在
 * duty x 50us 关断，只有 duty < 0.70 时采样点才落在下桥导通段里。
 * 再高就采不到相电流（电流环和保护会读到假值），所以要提速必须先把
 * DRV_SAMPLE_BACK 改小并重测 3.2，不能只抬这个数。
 * 0.68 x 3530 ≈ 2400rpm，这就是当前采样方案下的转速天花板。 */
#define SPEED_DUTY_MAX          0.68f

/* 低速降增益：霍尔测速的群延迟和转速成反比（6 边沿累加 = 2.5 个边沿间隔，
 * 450rpm 时 14ms、300rpm 时 28ms、150rpm 时 42ms）。增益不跟着降，低速时
 * "环路增益 / 延迟"成倍偏高，必然振荡。增益按 rpm / SPEED_GAIN_REF_RPM 缩放，
 * 下限 SPEED_GAIN_MIN（起转时 rpm=0，不能把增益压到 0），
 * SPEED_GAIN_REF_RPM 以上不缩放 —— 那一段本来就稳，不要去碰。 */
/* 稳态占空比 = 转速 / 本常量。它与母线电压成正比：
 * 24V 台架实测 300rpm 稳态占空比 0.17 -> 1765 rpm/占空比；
 * 换算到 48V 是 3530，正好对上 2026-12-09 实测的 451rpm @ 0.13。
 * 前馈用它，PI 只修残差。 */
#define SPEED_RPM_PER_DUTY_24V  1765.0f
/* 稳态占空比的固定偏置（死区 + 摩擦 + 线损）。
 *
 * 只用 d_ff = rpm/G 这种过零点的直线，低速会差一截：
 *   150rpm 实测稳态占空比 0.047，线性模型给 0.0425 -> 差 0.0045
 *   450rpm 实测 0.128，线性模型给 0.1275        -> 差 0.0005
 * 两点拟合 duty = rpm/3704 + 0.0065，两点都对得上。
 * 这个偏置的物理来源是固定的：死区 500ns/50us = 0.01 的占空比损失、
 * 静摩擦、以及低速时电流断续导致的额外压降。它跟母线电压无关
 * （死区损失按占空比算），所以不乘 kv。
 *
 * 有了它，积分就不必从零攒 0.005 的占空比 —— 原来那一段积分
 * 在 Ki 很小的时候要 1 秒以上，正是低速"一抽一抽"的能量来源。 */
#define SPEED_DUTY_OFS          0.0065f
#define SPEED_GAIN_REF_RPM      300.0f
#define SPEED_GAIN_MIN          0.3f
#define SPEED_REV_RPM           60.0f   /* 低于这个转速才允许换向 */
#define SPEED_RPM_ABS_MAX       3000    /* 目标转速绝对值上限（铭牌值） */

/* 位置环（级联）。单位：count = 一个霍尔边沿 = 1/(6*极对数) 圈机械角。
 * 4 极对 -> 一圈 24 个 count；30:1 减速箱 -> 输出轴一圈 720 个 count。 */
#define POS_KP                  10.0f   /* 每个 count 误差给多少 rpm */
#define POS_VMAX                700.0f  /* 位置移动时的最高转速 */
#define POS_KP_V                0.0008f /* 速度环 P */
#define POS_KI_V                0.000015f/* 速度环 I（1kHz） */
#define POS_DUTY_MAX            0.50f   /* 位置模式占空比上限 */
/* 到位判定死区。2026-12-07：6.1 / 6.2 六次停位全部落在 aperr=2，一次不差
 * （22 / 0 / 22 / 0 / 22 / 0），说明定位误差就是死区本身，既不是抖动也不是
 * 定位不准 —— 刹车点跟着死区走，停在 target-死区 这个边沿上。
 *
 * 2026-12-08 改成 0：只有死区归零才会正好停在目标边沿上，6.1 那个
 * “转一圈差 2 count（30 度机械角）”才消得掉。
 * 依据：6.2 原始帧里刹车瞬间转速 31rpm，之后 pos 一个 count 都没动，
 * 说明滑行不到 1 个 count，落到目标边沿后不会冲过头。
 *
 * 1 count 仍是霍尔反馈的硬下限：实测误差能到 0，但真实残差仍在 15 度以内。
 * 要更细只能靠角度估计（hall_est_t，目前只打印诊断，不进到位判定）。 */
#define POS_DEADBAND            0       /* 0 = 必须正好停在目标边沿上 */

/* “位置无进展”看门狗的阈值，单独拆出来。
 * 死区归零后如果还沿用 POS_DEADBAND，只要 aperr>=1 持续 3 秒就会停机，
 * 而 aperr=1 恰恰是“差一点没到位、正在往回赶”的正常中间态。
 * 真跑飞或方向反了，误差会一路涨大，2 count 足够区分这两种情况。 */
#define POS_WATCH_ERR           2       /* 3 秒内误差没变小且 > 2 count 就停机 */

/* 力矩（电流）环。反馈是三相电流绝对值最大者（六步换相下任何时刻只有两相导通）。
 *
 * 与旧版的区别：
 *   旧版跑在 1kHz 任务里、反馈是 50ms 低通的相电流 -> 带宽只有几赫兹；
 *   现在跑在 TIM1_CC4 中断里（20kHz）、反馈是 PWM 同步采到的瞬时电流，
 *   带宽提到 100Hz 量级，能真正做"恒转矩/恒拉力"。
 *
 * 参数含义：误差单位是 A，输出是占空比。
 *   稳态关系 duty ≈ I*R/Vbus = I*0.4/24 = 0.0167 per A，
 *   所以 Kp 取 0.04 时，1A 误差给出 4% 占空比，约 2.4 倍于稳态需求。
 * 串口可以在线调：A<kp*1000>  B<ki*1e6>，例如 A40 B600。 */
#define TRQ_KP                  0.04f   /* 每安培误差给多少占空比 */
#define TRQ_KI                  0.0006f /* 积分，20kHz 每拍 */
#define TRQ_DUTY_MAX            0.45f
#define TRQ_IMAX                15.0f   /* 目标电流上限（电机额定 20A，先留余量） */
#define TRQ_SLEW                0.002f  /* 每拍最多变化多少占空比（20kHz -> 40/s） */
#define TRQ_HARD_MUL            1.5f    /* 瞬时电流超过 1.5 倍上限直接关占空比 */

/* 中断里的硬件级过流保护：三相瞬时值任一超过它，立刻关管。
 * 必须用瞬时值：短路电流上升极快，0.4ms 的滑动平均延迟会多放行十几个安。
 * 代价是噪声会直接进来，所以阈值在 motor_start 里按 8*sigma 自适应抬高。 */
#define IPHASE_HARD_A           40.0f

/* ==========================================================================
 *                              内部变量
 * ========================================================================== */

typedef enum {
    MODE_STOP = 0,
    MODE_OPENLOOP,
    MODE_HALL,
    MODE_POS,           /* 位置控制：位置P -> 速度PI -> 占空比 */
    MODE_TORQUE         /* 力矩（电流）控制 */
} mode_e;

static volatile mode_e g_mode = MODE_STOP;
static float    s_duty        = 0.0f;
static float    s_duty_target = 0.0f;
static float    s_elec_hz     = OL_ELEC_HZ_START;
static uint8_t  s_ol_step     = 0;
static uint32_t s_ol_next_us  = 0;
static uint32_t s_ramp_tick   = 0;
static drv_sample_t s_smp;
static uint8_t   s_clk_fallback = 0;    /* 1 = HSE 起振失败，已降级到 HSI */
static float     s_spd_int      = 0.0f; /* 速度环积分项 */
static float     s_spd_target   = 300.0f; /* 速度模式目标 rpm，可由串口改，可为负=反转 */
static int8_t    s_spd_dir      = 1;      /* 速度模式当前方向，符号取自 s_spd_target */
static float     s_spd_ref      = 0.0f; /* 速度环实际追的参考转速（斜坡后） */
static uint32_t  s_spd_rev_ms   = 0;      /* 换向等待计时起点，超时保护用 */
static int32_t   s_pos_target   = 0;    /* 位置模式目标 count */
static float     s_pos_int      = 0.0f; /* 位置环速度积分 */
static int8_t    s_pos_dir      = 1;    /* 位置模式当前方向 */
static int32_t   s_pos_best     = 0x7FFFFFFF; /* 位置模式见过的最小误差 */
static uint32_t  s_pos_ok_ms    = 0;    /* 上次刷新最小误差的时刻 */
static uint8_t   s_pos_braking  = 0;    /* 1 = 到位刹车中，暂停换相 */

/* 到位瞬间的诊断锁存（只打印，不参与控制）。
 * 刹车那一刻 count 刚跳到目标边沿、since≈0，所以 pos_f 必然≈目标 ——
 * 它量的是"到达点准不准"，不是过转量。真正的过转是刹车之后的滑行，
 * 而滑行期间估计器会按恒速一路外推到 count+1 再判无效，读不出残差。
 * 滑行距离 ≈ v²/(2a)，所以把到位瞬间的转速一并锁存，它才是决定过转的量。
 * period_us 是一阶平滑后的间隔（p = 3p/4 + dt/4，时间常数约 3~4 个边沿），
 * 比 6 边沿窗口的 rpm_u 新鲜（20rpm 时窗口滞后 750ms，平滑值约 150ms），
 * 但它不是最近一个边沿的原始间隔，别当单边沿读数用。 */
static uint8_t   s_arr_latched  = 0;    /* 1 = 已锁存过到位瞬间 */
static uint32_t  s_arr_seq      = 0;    /* 第几次到位（6.2 往复会数到 6） */
static int32_t   s_arr_count    = 0;    /* 到位瞬间的整数 count */
static float     s_arr_pos_f    = 0.0f; /* 到位瞬间的 pos_f */
static float     s_arr_frac     = 0.0f; /* 到位瞬间本段已走过的电角度 */
static uint8_t   s_arr_valid    = 0;    /* 到位瞬间估计是否有效 */
static uint32_t  s_arr_period   = 0;    /* 到位瞬间一阶平滑后的间隔 us */
static float     s_arr_rpm      = 0.0f; /* 到位瞬间速度环看到的 rpm（6 边沿窗口） */
static float     s_trq_target   = 0.0f; /* 力矩模式目标相电流 A */
static float     s_trq_int      = 0.0f; /* 力矩环积分 */
static int8_t    s_trq_dir      = 1;    /* 力矩模式方向 */
/* 电流环增益做成变量，串口 A/B 可以在线整定，不用每次改代码重编译 */
static float     s_trq_kp       = TRQ_KP;
static float     s_trq_ki       = TRQ_KI;
static volatile uint8_t s_oc_fast = 0;  /* 中断里发现瞬时过流，等主循环处理 */
static volatile float   s_ipk     = 0.0f;  /* 相电流峰值保持（约 50ms 衰减） */
static volatile float   s_i_pub[3];     /* 中断发布的滤波后三相电流，主循环读这个 */

/* ---- FOC 预研：只读诊断，不参与控制 ----
 * 目的：量一下现有六步换相的电流矢量幅值在一个电周期内波动多大，
 * 再决定 FOC 值不值得做。
 *
 * Clarke 用等幅值形式：|i| = sqrt(ia^2 + ib^2) 就是电流矢量幅值。
 * 六步换相下任一时刻只有两相导通（一相 +I、一相 -I、第三相 0），
 * 所以理想 |i| 恒为 2I/sqrt(3) ≈ 1.155 I —— 它不随换相步变化。
 * |i| 的波动只来自换相电流跌落和绕组电流纹波，这部分不需要转子角度。
 *
 * FW 3.0 改成"按换相状态分组求均值"，不再报 min/max：
 * min/max 是噪声最敏感的统计量。FW 2.9 实测 |i| 最小 0.02 / 最大 1.82 /
 * 平均 0.31，而 32 点平均后的纯噪声 |i| 平均就有 0.307、最大 0.665，
 * 信号和噪声分不开。分组后每个状态 ~16 个样本（150rpm），单组噪声降到
 * 0.06A，直接给出"六个换相状态各自的 |i| 均值"—— 这才是六步纹波该有的形状，
 * 也是以后和 FOC 对比的基准。
 *
 * Park 需要转子电角度，这里用估计器的 elec_deg（扇区标定后的绝对电角度，
 * 见 bsp_hall.c 的 Hall_GetEst）。改造前用的是 pos_f x 60 度，那个口径
 * 把每个 count 当成 60 度，而实际扇区宽度 45~78 度，带 +-20 度系统误差。
 *
 * 但霍尔边沿和转子 d 轴的夹角从来没标定过，所以 Id/Iq 的绝对值没有意义，
 * 只有它们在一个电周期内的波动幅度有意义，不能当成转矩脉动读。
 * （d 轴对齐要给一段 Id 电流看转子停在哪，那是单独一步。） */
static struct {
    int32_t  last_count;                 /* 上次采样时的霍尔计数，用来发现边沿 */
    uint16_t armed;                      /* 1 = 已对齐到边沿并在累积 */
    uint16_t bucket;                     /* 当前换相状态 0..5 */
    uint16_t edges;                      /* 自上次发布以来经过的边沿数 */
    uint16_t n[6];                       /* 每个状态的样本数 */
    float    imag_sum[6];                /* 每个状态的 |i| 累加 */
    float    iq_sum[6];
    float    id_sum[6];
    uint16_t est_ok;                     /* 估计器判有效的拍数 */
    uint16_t total;                      /* 本窗口总拍数 */
} s_foc_acc;

static struct {
    float    imag[6];                    /* 六个换相状态的 |i| 均值 */
    float    span;                       /* 六个均值里最大-最小 */
    float    rip;                        /* span / 最大值，% */
    float    imag_avg;                   /* 六个均值的平均 */
    float    iq_avg, id_avg;
    uint16_t nmin, nmax;                 /* 每组样本数的最小/最大 */
    uint16_t total;
    uint16_t est_pct;                    /* 窗口内估计器有效的比例 */
    float    err_max_deg;                /* 本次运行以来外推偏差的最大值 */
    uint8_t  valid;
} s_foc_res;

/* 实际生效的过流阈值。motor_start 按实测噪声算出来后写进来，
 * 保护逻辑只读这两个值，不再直接用 IPHASE_HARD_A / IPHASE_MAX_A。 */
static volatile float s_oc_hard_a = IPHASE_HARD_A;   /* 中断级，瞬时值 */
static volatile float s_oc_soft_a = IPHASE_MAX_A;    /* 1kHz 级，滤波值 */
static volatile uint16_t s_oc_hold = 0u;   /* 软保护连续超限拍数（1kHz 计） */
static volatile float   s_oc_last_a = 0.0f; /* 触发停机时的电流，留给日志 */
static uint16_t  s_flags        = 0;    /* 故障位 */
static uint16_t  s_tele_hz      = 10;   /* 遥测频率 */
static uint32_t  s_tele_next    = 0;

/* 按键 */
typedef struct {
    GPIO_TypeDef *port;
    uint16_t      pin;
    uint8_t       last_raw;
    uint8_t       stable;
    uint8_t       cnt;
} btn_t;

static btn_t s_btn[3] = {
    { KEY0_PORT, KEY0_PIN, 1, 1, 0 },
    { KEY1_PORT, KEY1_PIN, 1, 1, 0 },
    { KEY2_PORT, KEY2_PIN, 1, 1, 0 },
};

static void SystemClock_Config(void);
static void bsp_led_key_init(void);
static void bsp_boot_signal(void);
static void btn_scan(void);
static void motor_start(mode_e m);
static void motor_stop(const char *why);
static void task_1ms(void);
static void task_foc_probe(void);
static void task_report(void);
static void task_position(void);
static void task_cmd(void);
static void noise_probe_tick(void);   /* N 噪声探针，主循环每 1ms 调一次 */
static void task_telemetry(void);

/* 霍尔/电流异常诊断：只打印，不参与任何控制（见 task_hall_diag 实现处说明） */
static void task_hall_diag(void);

/* ==========================================================================
 *                                  主函数
 * ========================================================================== */

/* 2026-12-09：本函数的初始化段在一次工具误操作中被删，已按 git HEAD 的
 * 结构重建。调用序列与每条 printf 字符串用原始 main.o 的 77 个重定位符号
 * 逐项比对过，完全一致；若日后发现初始化行为异常，优先怀疑这里。 */
int main(void)
{
    HAL_Init();
    SystemClock_Config();

    /* LED 先就位：串口看不到东西时，靠闪灯判断程序到底跑没跑 */
    bsp_led_key_init();
    bsp_boot_signal();          /* 绿灯闪 3 下 = 程序已进 main */

    UART_Init();
    TIME_Init();

    HAL_Delay(200);             /* 等 USB-TTL / 串口助手就绪，避免开头几个字节丢掉 */

    printf("\r\n==============================================\r\n");
    printf(" 探索者F407 + POWER_DRV8353HR_V1 六步换相驱动\r\n");
    printf(" 调试口 USART3 (PB10=TX / PB11=RX) 115200-8-N-1\r\n");
    printf(" 编译时间: %s %s\r\n", __DATE__, __TIME__);
    printf("==============================================\r\n");
    if (s_clk_fallback) {
        printf("[警告] HSE 8MHz 起振失败，已降级到内部 HSI 16MHz\r\n");
    }

    /* 先关管再使能外设，顺序不能反 */
    DRV_Init();          /* EN=低，TIM1 跑起来但三相栅极全关 */
    Hall_Init();
    ADC_Init();

    HAL_Delay(100);      /* 等 ADC 缓冲稳定 */

    ADC_GetSample(&s_smp);
    printf("[自检] VBUS=%.2fV IBUS=%.2fA NTC=%.1fC  (实测 VDDA=%.3fV)\r\n",
           s_smp.vbus, s_smp.ibus, s_smp.temp_c, ADC_GetVdda());
    printf("[自检] 三相电流原始码 %u/%u/%u, 霍尔=%u%u%u\r\n",
           s_smp.raw[ADC_IDX_IOUTA], s_smp.raw[ADC_IDX_IOUTB], s_smp.raw[ADC_IDX_IOUTC],
           (Hall_ReadRaw() >> 2) & 1u, (Hall_ReadRaw() >> 1) & 1u, Hall_ReadRaw() & 1u);
    /* 原始码留着方便一点定标：母线电压分压比、母线电流零点都能反算 */
    printf("[自检] 原始码 VBUS=%u CBUS=%u NTC=%u\r\n",
           s_smp.raw[ADC_IDX_VBUS], s_smp.raw[ADC_IDX_CBUS], s_smp.raw[ADC_IDX_NTC]);

    /* 功率板没上电时，P2 上所有模拟量都是悬空的：
     * 相电流会乱跳几十安、NTC 显示七八十度、IBUS 也有几安，全是假值。
     * 先把前提点出来，否则很容易去追一个根本不存在的故障。 */
    if (s_smp.vbus < 2.0f) {
        printf("[自检] >> 功率板未上电（VBUS=%.2fV）：IBUS / NTC / 三相电流都是悬空读数，无意义\r\n",
               s_smp.vbus);
        printf("       >> FAULT 为低也正常：DRV8353 的 3.3V 没建立，nFAULT 被钳在低电平\r\n");
        printf("       >> 先给功率板 VCC/PGND 接 24V（限流 0.5A），再回到这一步\r\n");
    } else {
        if (DRV_IsFault()) {
            printf("[自检] !! FAULT 为低，驱动芯片在报故障，禁止启动 !!\r\n");
            printf("       先查：母线极性、电压范围、电机相线是否短路\r\n");
        } else {
            printf("[自检] FAULT 正常（高电平）\r\n");
        }
    }

    uint8_t hall_raw = Hall_ReadRaw();
    if (hall_raw == 0u || hall_raw == 7u) {
        printf("[自检] !! 霍尔状态 %u%u%u 非法：霍尔没接 / 没供电 / 上拉缺失\r\n",
               (hall_raw >> 2) & 1u, (hall_raw >> 1) & 1u, hall_raw & 1u);
    }

    /* VBUS 低于 2V 上面已判为"功率板未上电"，这里不重复报警 */
    if (s_smp.vbus >= 2.0f) {
        if (s_smp.vbus < VBUS_MIN_V || s_smp.vbus > VBUS_MAX_V) {
            printf("[自检] !! 母线电压 %.2fV 不在 %.0f~%.0fV, 检查电源或分压标定 !!\r\n",
                   s_smp.vbus, VBUS_MIN_V, VBUS_MAX_V);
        } else {
            printf("[自检] 母线电压正常\r\n");
        }
    }

    /* 停机状态下预标定三相电流零点。
     * 注意：此时 DRV_EN 还是低，驱动器在 sleep，电流放大器没开，
     * 这次标定只能算"粗值"，真正可用的零点在 motor_start() 使能后重标。 */
    ADC_CalibrateOffset(ADC_CAL_DEFAULT_N);
    ADC_GetSample(&s_smp);
    printf("[标定] 预标零点（驱动器未使能，仅供参考）: IA=%.3fA IB=%.3fA IC=%.3fA\r\n",
           s_smp.iout_a, s_smp.iout_b, s_smp.iout_c);

    printf("\r\n操作说明：\r\n");
    printf("  KEY0(PE4) = 开环六步, 电频率 %.0f->%.0fHz, 占空比 %.0f%%\r\n",
           OL_ELEC_HZ_START, OL_ELEC_HZ_END, DUTY_TARGET_OL * 100.0f);
    printf("  KEY1(PE3) = 霍尔闭环六步, 占空比 %.0f%%\r\n", DUTY_TARGET_HALL * 100.0f);
    printf("  KEY2(PE2) = 停机\r\n");
    printf("  ★首次通电请用限流电源, 从 12V/1A 开始\r\n\r\n");

    uint32_t last_1ms = HAL_GetTick();
    uint32_t last_5ms = last_1ms;
    uint32_t last_1s  = last_1ms;

    while (1) {
        uint32_t now = HAL_GetTick();

        if ((uint32_t)(now - last_1ms) >= 1u) {
            last_1ms = now;
            task_1ms();
            task_telemetry();
            task_foc_probe();
            task_hall_diag();
            noise_probe_tick();
        }
        if ((uint32_t)(now - last_5ms) >= 5u) {
            last_5ms = now;
            btn_scan();
            task_cmd();
        }
        if ((uint32_t)(now - last_1s) >= 1000u) {
            last_1s = now;
            task_report();
        }
    }
}

/* ==========================================================================
 *                          霍尔跳变 -> 立即换相
 * ========================================================================== */

void Hall_OnEdge(uint8_t raw)
{
    /* 换相：上报用的慢速滑动平均必须清空，否则 1.6ms 的窗口会跨霍尔状态，
     * 把相邻状态的导通电流混进本状态的"悬空相"（实测残差几乎全部来自这条尾巴）。
     * 这一句必须放在下面的 if 之外：停机和其它模式下同样要清。 */
    ADC_ResetSlowAvg();

    if (g_mode == MODE_HALL) {
        DRV_ApplyHall(raw);
    } else if ((g_mode == MODE_POS && !s_pos_braking) || g_mode == MODE_TORQUE) {
        /* 到位刹车期间不能用换相覆盖刹车状态 */
        DRV_ApplyHall(raw);
    }
}

/* ==========================================================================
 *                              1ms 周期任务
 * ========================================================================== */

/* 位置环：位置 P -> 速度目标 -> 速度 PI -> 占空比
 * count 单位说明：一个 count = 一个霍尔边沿 = 1/(6*4) = 1/24 圈（电机轴）
 * 30:1 减速箱后，输出轴一圈 = 720 count */
static void task_position(void)
{
    int32_t pos   = Hall_GetCount();
    int32_t perr  = s_pos_target - pos;
    int32_t aperr = (perr >= 0) ? perr : -perr;

    float rpm_u = Hall_GetSpeedRpm(MOTOR_POLE_PAIRS);
    float vmeas = (float)Hall_GetDir() * rpm_u;      /* 带符号，仅用于显示/死区判断 */

    /* 关键：占空比永远是正数，方向靠 DRV_SetDirection 的镜像实现。
     * 所以速度环必须在"沿当前方向"的坐标里算，否则反转时误差为负、
     * PI 输出被钳到 0，电机纹丝不动（实测就是这样）。 */
    float v_along = vmeas * (float)s_pos_dir;

    /* 安全：3 秒内位置误差没有变小，说明方向反了 / 堵转 / 推不动，
     * 继续推会一路跑飞，直接停机 */
    uint32_t now = HAL_GetTick();
    if (aperr < s_pos_best) {
        s_pos_best    = aperr;
        s_pos_ok_ms   = now;
    } else if (aperr > POS_WATCH_ERR && (uint32_t)(now - s_pos_ok_ms) > 3000u) {
        motor_stop("位置无进展(方向反/堵转)");
        return;
    }

    /* 到位：误差进死区 -> 先刹车再断电。
     * 只靠滑行的话每次停的位置都不一样（惯量小也会漂），
     * 短接绕组能把转速迅速压到 0，重复性明显好。 */
    if (aperr <= POS_DEADBAND) {
        if (!s_pos_braking) {
            /* 只在"刚进入到位态"的那一拍锁存：之后每毫秒都会重入这个分支 */
            hall_est_t  est;
            hall_info_t hi;
            Hall_GetEst(&est);
            Hall_GetCopy(&hi);
            s_arr_latched = 1u;
            s_arr_seq++;
            s_arr_count  = pos;
            s_arr_pos_f  = est.pos_f;
            s_arr_frac   = est.frac_deg;
            s_arr_valid  = est.valid;
            s_arr_period = hi.period_us;
            s_arr_rpm    = rpm_u;
        }
        s_pos_int     = 0.0f;
        s_duty        = 0.0f;
        s_duty_target = 0.0f;
        s_pos_braking = 1;
        s_pos_ok_ms   = now;        /* 已经在位，持续刷新看门狗 */
        if (fabsf(vmeas) > 15.0f) {
            DRV_Brake();
        } else {
            DRV_Coast();
        }
        return;
    }
    if (s_pos_braking) {
        /* 从刹车态回到正常驱动：必须按当前霍尔重新通电。
         * 刹车时三相下桥全通、三个 CCR 都被写成 0，只改占空比的话
         * 会变成"两相常通低边 + 一相 PWM"的错误组合；而且转子静止时
         * 没有霍尔边沿，DRV_ApplyHall 也不会被调用，会一直卡在刹车态。 */
        s_pos_braking = 0;
        DRV_ApplyHall(Hall_ReadRaw());
    }

    float vcmd = POS_KP * (float)perr;
    if (vcmd >  POS_VMAX) vcmd =  POS_VMAX;
    if (vcmd < -POS_VMAX) vcmd = -POS_VMAX;
    /* 小误差时给个最小速度，避免"差几个 count 就推不动" */
    if (vcmd >= 0.0f && vcmd < 20.0f) vcmd =  20.0f;
    if (vcmd <  0.0f && vcmd > -20.0f) vcmd = -20.0f;

    /* 反向必须先把转速降下来：六步换相不能瞬间反转 */
    int8_t want = (vcmd >= 0.0f) ? 1 : -1;
    if (want != s_pos_dir) {
        if (fabsf(vmeas) > 60.0f) {
            s_duty    = 0.0f;
            s_pos_int = 0.0f;
            DRV_SetDuty(0.0f);
            return;
        }
        s_pos_dir = want;
        DRV_SetDirection(want);
        s_pos_int = 0.0f;
    }

    float vcmd_along = fabsf(vcmd);          /* 方向已定，这里只关心大小 */
    float verr = vcmd_along - v_along;
    s_pos_int += POS_KI_V * verr;
    if (s_pos_int < 0.0f)         s_pos_int = 0.0f;
    if (s_pos_int > POS_DUTY_MAX) s_pos_int = POS_DUTY_MAX;

    float d = s_pos_int + POS_KP_V * verr;
    if (d < 0.0f)         d = 0.0f;
    if (d > POS_DUTY_MAX) d = POS_DUTY_MAX;

    /* 占空比限速，避免一上来就顶满 */
    if (d > s_duty + 0.003f) d = s_duty + 0.003f;
    if (d < s_duty - 0.006f) d = s_duty - 0.006f;

    s_duty        = d;
    s_duty_target = d;
    DRV_SetDuty(d);
}

/* 力矩（电流）环：把相电流推到目标值。
 * 由 MOTOR_FastTick() 在 TIM1_CC4 中断里以 20kHz 调用，
 * 传入的是 PWM 同步采样得到的瞬时三相电流。 */
static void ctrl_current(const float i[3], uint8_t ok)
{
    if (!ok || !DRV_IsEnabled()) {
        s_trq_int = 0.0f;
        if (s_duty > 0.0f) {
            s_duty = 0.0f;
            DRV_SetDuty(0.0f);
        }
        return;
    }

    float imax = fabsf(i[0]);
    if (fabsf(i[1]) > imax) imax = fabsf(i[1]);
    if (fabsf(i[2]) > imax) imax = fabsf(i[2]);

    /* 硬限：读数明显超出上限就直接关，别让积分去追 */
    if (imax > TRQ_IMAX * TRQ_HARD_MUL) {
        s_trq_int = 0.0f;
        s_duty    = 0.0f;
        DRV_SetDuty(0.0f);
        return;
    }

    float err = s_trq_target - imax;

    /* 先算"想要的输出"，再做三重限幅（绝对上下限 + 每拍速率），
     * 最后统一做抗积分饱和。 */
    float d_raw = s_trq_int + s_trq_kp * err;
    float d = d_raw;

    if (d > TRQ_DUTY_MAX) d = TRQ_DUTY_MAX;
    if (d < 0.0f)         d = 0.0f;

    /* 每拍最多变化 TRQ_SLEW（20kHz 下相当于 40/s），
     * 避免一条阶跃指令直接把占空比从 0 顶到 45% */
    if (d > s_duty + TRQ_SLEW) d = s_duty + TRQ_SLEW;
    if (d < s_duty - TRQ_SLEW) d = s_duty - TRQ_SLEW;

    if (d != d_raw) {
        /* 输出被削过 -> 把积分反算回"刚好能产生 d"的值。
         * 不做这一步的话，起步时 P 项一直顶在限幅上，积分会一路堆到最大值，
         * 电流冲过目标之后要很久才退出来（会直接顶到过流保护）。 */
        s_trq_int = d - s_trq_kp * err;
        if (s_trq_int < 0.0f)         s_trq_int = 0.0f;
        if (s_trq_int > TRQ_DUTY_MAX) s_trq_int = TRQ_DUTY_MAX;
    } else {
        s_trq_int += s_trq_ki * err;
        if (s_trq_int < 0.0f)         s_trq_int = 0.0f;
        if (s_trq_int > TRQ_DUTY_MAX) s_trq_int = TRQ_DUTY_MAX;
    }

    s_duty        = d;
    s_duty_target = d;
    DRV_SetDuty(d);
}

/* ==========================================================================
 *  20kHz 快节拍：由 TIM1_CC4 中断调用（PWM 周期末的采样窗口内）
 *
 *  这里是 ADC 的主导者：先读上一轮转换结果，用完再启动下一轮，
 *  所以中断里看到的永远是完整的一轮数据，不存在"读到一半被覆盖"。
 * ========================================================================== */
void MOTOR_FastTick(void)
{
    float i[3], r[3];
    uint8_t ok;

    /* i[] = 8 点滑动平均（sigma 1.77A），给电流环/遥测/软件保护；
     * r[] = 同一拍的瞬时值，只给中断级硬过流。 */
    ok = ADC_GetPhaseCurrents(&i[0], &i[1], &i[2]);
    ADC_GetPhaseRaw(&r[0], &r[1], &r[2]);

    /* 发布快照 + 峰值保持，供主循环显示与保护使用。
     * 为什么不让主循环自己去读 ADC 缓冲：主循环随时可能读到"正在被转换覆盖"
     * 的半更新数据，而且和中断抢同一份缓存。这里统一由中断发布，最干净。 */
    if (ok) {
        float m = fabsf(i[0]);
        if (fabsf(i[1]) > m) m = fabsf(i[1]);
        if (fabsf(i[2]) > m) m = fabsf(i[2]);

        /* 瞬时值的最大相，只给硬过流判 */
        float mr = fabsf(r[0]);
        if (fabsf(r[1]) > mr) mr = fabsf(r[1]);
        if (fabsf(r[2]) > mr) mr = fabsf(r[2]);

        s_i_pub[0] = i[0];
        s_i_pub[1] = i[1];
        s_i_pub[2] = i[2];

        /* 峰值保持，0.999 每拍衰减 -> 约 50ms 落回。
         * 这里存的是滤波值：瞬时值的话 3000 个样本的噪声期望峰值就是 20A，
         * 正好等于 IPHASE_MAX_A，纯噪声就能误停机。 */
        if (m > s_ipk) {
            s_ipk = m;
        } else {
            s_ipk *= 0.999f;
        }

        /* 硬件级过流：只在运行态判，超了立刻断电，故障留给 1kHz 任务去报。
         *
         * 以前这里只调 DRV_Coast()（清 CCER），但 s_gate_on 还是 1，
         * 紧接着下面的 Hall_Sample() 只要抓到边沿，Hall_OnEdge -> DRV_ApplyHall
         * 就会把栅极重新打开 -- 保护等于没做，实际退化成"短路制动"。
         * 改成 DRV_Disable()：关管 + 拉低 EN + s_gate_on=0，
         * apply_step 看到 s_gate_on==0 就不会再开管，彻底锁死，
         * 只有下一次 motor_start() 的 DRV_Enable() 能解除。 */
        if (g_mode != MODE_STOP && mr > s_oc_hard_a) {
            DRV_Disable();
            s_oc_fast = 1;
        }
    } else {
        s_i_pub[0] = s_i_pub[1] = s_i_pub[2] = 0.0f;
        /* 原来这里既不更新也不衰减 s_ipk：一旦连续几拍读到不自洽的数据，
         * 峰值就永久冻结在那个瞬态值上，1kHz 任务随后按它判过流 -> 误停机。
         * 实测现象：IBUS 只有 0.2A 却报"相电流过大(疑似堵转)"。 */
        s_ipk *= 0.999f;
    }

    Hall_Sample();                  /* 霍尔状态机（20kHz 采样 + 连续确认） */

    if (g_mode == MODE_TORQUE) {
        ctrl_current(i, ok);
    }

    /* 本周期数据已经全部用完，最后才启动下一轮转换。
     * 这样中断里读到的永远是"上一次转换的完整结果"，不存在半更新。 */
    ADC_StartFastScan();
}

static void task_1ms(void)
{
    ADC_GetSample(&s_smp);

    /* 霍尔不再在这里轮询。
     * 20kHz 的 TIM1_CC4 中断已经把 Hall_Sample() 跑满了，
     * 再从主循环插一次会和中断抢同一套状态机（s_pend_cnt / s_hall 会被踩）。 */

    /* ---- 软件保护：任何一条触发都立刻停机 ---- */
    if (g_mode != MODE_STOP) {
        if (s_oc_fast)              { s_oc_fast = 0; motor_stop("瞬时过流(中断级)"); return; }
        if (DRV_IsFault())          { motor_stop("FAULT 拉低");   return; }
        if (s_smp.vbus > VBUS_MAX_V){ motor_stop("母线过压");     return; }
        if (s_smp.vbus < VBUS_MIN_V){ motor_stop("母线欠压");     return; }
        if (s_smp.ibus > IBUS_MAX_A){ motor_stop("母线过流");     return; }
        if (s_smp.temp_c > TEMP_MAX_C){ motor_stop("功率板过温"); return; }
        /* 相电流软保护：连续 OC_SOFT_HOLD_MS 毫秒超限才停机。
         *
         * 为什么不用峰值保持：s_ipk 取的是 50ms 内的最大值（极值统计），
         * 而本板噪声是差模耦合的（相邻采样相关，8 点滑动平均压不下去），
         * 噪声峰峰值 15.2A 加上换相瞬态就能越过 20A -- 实测真电流只有 0.8A
         * （IBUS 0.14A / duty 18%），是纯误动作。
         * 噪声尖峰是孤立的，凑不满连续窗口；真实堵转是持续的，10ms 内切断。
         *
         * 用 s_i_pub（当前滤波值）而不是 s_ipk：
         * 持续超限要看"这一拍是否仍超限"，峰值保持会把它顶在高位不降。 */
        {
            float m = fabsf(s_i_pub[0]);
            if (fabsf(s_i_pub[1]) > m) m = fabsf(s_i_pub[1]);
            if (fabsf(s_i_pub[2]) > m) m = fabsf(s_i_pub[2]);

            if (m > s_oc_soft_a) {
                s_oc_last_a = m;
                if (++s_oc_hold >= OC_SOFT_HOLD_MS) {
                    s_oc_hold = 0u;
                    motor_stop("相电流过大(疑似堵转)");
                    return;
                }
            } else {
                s_oc_hold = 0u;      /* 断一拍就重新计数，不累加 */
            }
        }
    }

    if (g_mode == MODE_STOP) {
        return;
    }

    /* ---- 霍尔闭环：速度环（PI）----
     * 之前闭环是固定 15% 占空比，电机只会停在"电磁转矩 = 负载转矩"的平衡点，
     * 不会自己往上加速。转速要能攀升必须靠闭环调节占空比。 */
    if (g_mode == MODE_POS) {
        task_position();
        return;                     /* 位置模式走自己的环，不走下面 */
    }

    if (g_mode == MODE_TORQUE) {
        /* 力矩环跑在 20kHz 的 TIM1_CC4 中断里（见 MOTOR_FastTick），
         * 这里直接返回：绝对不能掉到下面的速度环/软起动去改占空比。 */
        return;
    }

    if (g_mode == MODE_HALL) {
        /* ---- 转速单帧限幅（只给控制环用，遥测仍发原值）----
         *
         * 霍尔毛刺被 hall_apply() 判成"跳两格"时，那里只更新 step、
         * 不更新 s_hall.last_us（故意的，避免把毛刺当边沿）。后果是紧接着的
         * since 变大，Hall_GetSpeedRpm() 里的缺边沿补偿把 cyc 加大，
         * 转速读数会出现一次 20%~30% 的凹陷 —— 但 count 不动，位置增量完全正常。
         *
         * 2026-12-09 12:40 的 4.2b 就是：rpm 451->393->387->453，
         * 而同一批 dpos 全程 +9/50ms（=450rpm），转子根本没掉速。
         * 环路去追这种假信号只会白抖一下。
         *
         * 判据：偏离上一拍超过 25% 且持续不到 50ms 的，当毛刺丢掉；
         * 持续 50ms 以上就认为是真变化（真加速/真堵转），立刻接受。
         * 真实加减速在 1ms 内的变化只有几个 rpm，25% 的门槛碰不到。 */
        float rpm_raw = Hall_GetSpeedRpm(MOTOR_POLE_PAIRS);
        float rpm     = rpm_raw;
        {
            static float    s_hold    = 0.0f;
            static uint32_t s_dev_ms  = 0u;
            static uint8_t  s_in_dev  = 0u;
            uint32_t now_ms = HAL_GetTick();

            if (s_hold > 1.0f) {
                float dev = (rpm_raw - s_hold) / s_hold;
                if (dev < 0.0f) dev = -dev;
                if (dev > 0.25f) {
                    if (!s_in_dev) { s_in_dev = 1u; s_dev_ms = now_ms; }
                    if ((uint32_t)(now_ms - s_dev_ms) < 50u) {
                        rpm = s_hold;               /* 50ms 内 -> 当毛刺 */
                    } else {
                        s_hold   = rpm_raw;         /* 持续 50ms -> 真变化 */
                        s_in_dev = 0u;
                    }
                } else {
                    s_hold   = rpm_raw;
                    s_in_dev = 0u;
                }
            } else {
                s_hold = rpm_raw;
            }
        }

        /* 换向：六步换相不能瞬间反转，必须先把转速压下来。
         * 压到 SPEED_REV_RPM 以下才切方向，然后按新方向重新通电
         * （转子几乎不动时没有霍尔边沿，Hall_OnEdge 不会帮我们换相）。 */
        int8_t want = (s_spd_target >= 0.0f) ? 1 : -1;
        if (want != s_spd_dir) {
            if (rpm > SPEED_REV_RPM) {
                /* 占空比归零 = 当前两个导通相都只走下桥，等效短路制动 */
                s_spd_int = 0.0f;
                s_duty    = 0.0f;
                DRV_SetDuty(0.0f);
                if ((uint32_t)(HAL_GetTick() - s_spd_rev_ms) > 3000u) {
                    motor_stop("换向超时(转速降不下来)");
                }
                return;
            }
            s_spd_dir = want;
            s_spd_ref = 0.0f;      /* 新方向从 0 重新斜坡 */
            s_spd_int = 0.0f;
            s_duty    = 0.0f;
            DRV_SetDirection(want);
            DRV_SetDuty(0.0f);
            DRV_ApplyHall(Hall_ReadRaw());
            return;
        }
        s_spd_rev_ms = HAL_GetTick();       /* 方向一致，计时清零 */

        /* ---- 目标转速斜坡 ----
         * 2026-12-07：实测 300rpm 起转超调约 26%（峰值约 382rpm）。离线仿真里单调 PI 增益
         * 压不下去（KP 提到 3 倍仍有约 20%），瓶颈是起转时占空比顶到 0.35（稳态 0.17 的两倍）
         * 加上电机的滞后（仿真里按 180ms 假设，这个值是由起转峰值反推的，不是实测）。
         * 所以改成把指令本身变缓：每毫秒最多变 1rpm。
         * 斜坡能把超调压到多少只是仿真预测（约 13%），以实测为准。
         * 双向都限速，串口中途改目标时同样走斜坡。
         * 注意：下面的增益缩放系数 k 仍然挂指令目标 s_spd_target，不挂 s_spd_ref ——
         * 挂 s_spd_ref 的话起转初期 k 只有 0.3，斜坡就白加了。 */
        float tgt = fabsf(s_spd_target);
        if (s_spd_ref < tgt) {
            s_spd_ref += SPEED_REF_RAMP_RPM_PER_MS;
            if (s_spd_ref > tgt) s_spd_ref = tgt;
        } else if (s_spd_ref > tgt) {
            s_spd_ref -= SPEED_REF_RAMP_RPM_PER_MS;
            if (s_spd_ref < tgt) s_spd_ref = tgt;
        }

        float err = s_spd_ref - rpm;

        /* ---- 增益按转速缩放（低速降增益）----
         *
         * 2026-12-05 把测速改成 6 边沿累加之后，200rpm 以上已经稳了，200rpm 以下
         * 还是一抽一抽。边界正好落在"延迟 / 增益"上：延迟与转速成反比，
         * 150rpm 时 42ms，是 300rpm 的两倍，而增益没变。
         * 症状链：占空比冲高 -> 转速冲过目标 -> PI 把占空比压到 0
         * （两个导通相都只走下桥 = 能耗制动）-> 电机被刹停 -> 再起转。
         *
         * 缩放系数挂在**目标转速**上，不是实测转速：挂在实测转速上时，超调阶段
         * 转速冲高 -> k 回到 1.0 -> 正好在最该收着的时候给了满增益，刹车更狠。
         * 挂在目标上，每个指令对应一个固定增益，起转和超调两个阶段都偏温和。
         *
         * 设计上的估算（不是实测）：6 边沿累加的群延迟约 2.5 个边沿间隔
         * = 6250/rpm 毫秒，增益按 rpm/300 缩放后 增益 x 延迟 约为 20.8ms，
         * 全转速一致；现在 200rpm（未缩放，约 31ms）已实测稳定，方向是对的。
         * 占空比上升斜率不缩放，起转时的"顶一下"还在，电机照样推得动。 */
        float k = fabsf(s_spd_target) * (1.0f / SPEED_GAIN_REF_RPM);
        if (k < SPEED_GAIN_MIN) k = SPEED_GAIN_MIN;
        if (k > 1.0f)            k = 1.0f;

        /* ---- 母线电压归一化（2026-12-09）----
         * 占空比最终体现为相电压，同一个占空比在 48V 下的出力是 24V 的两倍。
         * KP / KI / SPEED_DUTY_MAX 全是按 24V 台架整定的，直接搬到 48V：
         *   1) 有效环路增益翻倍，相位裕度不够；
         *   2) 0.35 的占空比上限在 48V 下对应远超 450rpm，积分在饱和区里卷死，
         *      退饱和又要靠 -0.004/ms 的下降斜率慢慢爬，于是形成极限环。
         *
         * 实测 2026-12-09 12:10 的 4.2b（48V，目标 450rpm）：
         *   rpm 在 300~649 之间来回，占空比 7% 与 17% 交替，
         *   霍尔 6 间隔离散度 53%~71%（振荡的结果，不是霍尔本身坏了）；
         *   同一批的 150rpm 段标准差只有 7.1 —— 因为那里 k=0.5 已经把增益压低，
         *   而 450rpm 时 k 被钳到 1.0，增益是满的。
         *
         * 所以把"增益"和"上限"一起乘 24/VBUS：
         *   24V 时 kv=1，行为与原来逐位一致；
         *   48V 时 kv=0.5，环路增益回到 24V 的水平，上限也降到 0.175
         *   （450rpm 实际只需要约 10%，仍有 75% 余量）。 */
        float kv = 24.0f / ((s_smp.vbus > 6.0f) ? s_smp.vbus : 24.0f);
        if (kv > 2.5f)  kv = 2.5f;      /* 低压时别把增益抬太猛 */
        if (kv < 0.15f) kv = 0.15f;     /* 高压时别把增益压没 */
        /* ---- 反电动势前馈 ----
         * 关键：前馈必须挂在**实测**转速上，不能挂在指令上。
         *
         * 挂指令（d_ff = ref / K）等于"按最终稳态值提前把占空比给足"，
         * 加速段占空比一直超前于转子实际需要，必然冲高；指令越陡越明显。
         * 2026-12-09 12:30 的 0->300 起转就是这个形状。
         *
         * 挂实测（d_ff = rpm / K）等价于补偿反电动势：只提供"维持当前转速
         * 所需的电压"，加速那部分仍然由 PI 输出。转速上来之后前馈自动跟上，
         * 积分就不必再攒一大截，末端也就不会过冲 —— 这正是 24V 那版
         * （没有前馈、全靠积分慢慢建立）手感更顺的原因。 */
        float rpm_per_duty = SPEED_RPM_PER_DUTY_24V / kv;   /* kv=24/V -> 等于 V/24 */
        /* 前馈仍挂指令转速。
         *
         * 试过挂实测（d_ff = rpm/K，反电动势补偿），起转确实平顺了，
         * 但低速段塌了：150rpm 时 6 边沿窗口本身就是 6 x 6667us = 100ms 的
         * 平均，前馈等于用 100ms 前的转速去算电压，相位严重滞后，
         * 反而把环路推出振荡 —— 实测 4.2 的 150 段从 std 0.5 退化到 27.6，
         * 范围 113~194。450rpm 时窗口只有 33ms，所以那个段看不出问题。
         *
         * 结论：前馈用指令（无滞后），过冲交给降低 KP 去解决。 */
        float d_ff = fabsf(s_spd_ref) / rpm_per_duty + SPEED_DUTY_OFS;

        /* ---- 上限随目标走 ----
         * 原来是固定值：上一版把它乘了 kv，48V 下变成 0.175，
         * 0.175 x 3530 ≈ 620rpm —— 这就是"只能跑到 600 多"的直接原因。
         * 现在给前馈的 1.8 倍余量，既能顶到高速，又不至于让积分在
         * 饱和区里卷死（之前 0~649rpm 那个极限环就是卷死造成的）。 */
        float dmax = d_ff * 1.8f + 0.04f;
        if (dmax > SPEED_DUTY_MAX) dmax = SPEED_DUTY_MAX;
        if (dmax < 0.06f)          dmax = 0.06f;
        /* 上限必须 >= 前馈：高速时 d_ff 会逼近 SPEED_DUTY_MAX，
         * 若 dmax 被压到 d_ff 以下，稳态也永远进不了线性区。 */
        if (dmax < d_ff) dmax = d_ff;

        /* ==== 抗积分饱和 + 起转冻结积分 ====
         *
         * 起转头 6 个边沿（150rpm 约 100ms）内 Hall_GetSpeedRpm 走单边沿回退，
         * 读数为 0 或严重滞后，err 恒等于 ref，积分会按最大值空转。
         * 2026-12-09 12:25 实测 0->150：占空比被顶到 0.063，转速冲到 250(+67%)，
         * 再一路刹到 126。所以未就绪时积分清零、只给前馈。
         *
         * 旧写法把积分单独钳在 +-0.20，与输出上限 dmax 无关：
         *   150rpm  dmax = 0.117   积分能爬到 0.20（高 71%）
         *   200rpm  dmax = 0.149   积分能爬到 0.20（高 34%）
         * 一旦输出顶到 dmax，环路就断了，积分却照长不误；退饱和只能靠
         *   Ki*k*kv*err = 6e-6 x 0.667 x 0.5 x 20 = 4e-5 /ms
         * 从 0.20 退回 0.117 要 2 秒以上 —— 这就是"一两秒抽一下"的成因，
         * 转速越低 dmax 越小、越明显，正好对上"200 这一段最差"。
         *
         * 现在改成标准做法：每一拍算完输出后，若被限幅，就把积分
         * 重新写成"刚好能产生这个输出"的值（integral tracking）。
         * 未限幅时 d == d_unsat，积分保持纯积分，行为与原来一致；
         * 限幅时积分跟着输出走，退出限幅立刻恢复线性，不需要等待。 */
        uint8_t ready = Hall_SpeedReady();
        /* ---- 未就绪时 P 也要冻结 ----
         *
         * 原来只冻结积分，P 照算。起转头 6 个边沿里读数是 0，
         * err = 150 恒定，P 直接给出 150 x 1.25e-4 = 0.019 的占空比，
         * 叠在前馈 0.049 上变成 0.072 —— 而 150rpm 稳态只需要 0.047。
         *
         * 2026-12-09 16:44 的 4.2as 实测：
         *   t=7424  rpm 读数 1.8    duty 0.058
         *   t=7474  rpm 读数 193.6  duty 0.072   <- 占空比早就过头了
         *   t=7524  rpm 读数 236.9  duty 0.045   <- 转速峰 +58%
         *   t=7624  rpm 读数 154.3
         * 同期 pos 增量是 +2/+5/+4/+3，说明转子确实冲到了 250 左右。
         *
         * 冻结 P 之后这段时间就是纯电压模式：输出 = 前馈 = 0.049，
         * 正好是 150rpm 的稳态占空比。转速自己爬到 150，等 6 边沿窗口
         * 攒满（150rpm 约 100ms）再交给 PI 修残差，交接时 err 已经很小。 */
        float p_term = ready ? (SPEED_KP * k * kv * err) : 0.0f;
        float dint = ready ? (SPEED_KI * k * kv * err) : 0.0f;

        if (ready) {
            s_spd_int += dint;
        }
        /* 未就绪时冻结积分，不清零。
         * motor_start() 里已经清过一次；运行中偶尔有一次间隔被作废
         * （毛刺/非法态会让 cycle_fill 归零）不该把学到的稳态修正量抹掉，
         * 否则 33~100ms 内输出退化成纯前馈，转速掉一下再补回来。 */

        float d_unsat = d_ff + s_spd_int + p_term;
        float d = d_unsat;
        if (d < 0.0f) d = 0.0f;
        if (d > dmax) d = dmax;
        uint8_t sat_abs = (d != d_unsat);      /* 被上下限硬卡住：真饱和 */

        /* 限速：允许每毫秒最多涨 0.002（0->30% 约 150ms），
         * 否则一起步 PI 就直接给 20%+，电流冲击很大 */
        float d_rate = d;
        if (d_rate > s_duty + 0.002f) d_rate = s_duty + 0.002f;
        if (d_rate < s_duty - 0.004f) d_rate = s_duty - 0.004f;
        if (d_rate < 0.0f) d_rate = 0.0f;
        uint8_t sat_rate = (d_rate != d);      /* 只是被速率限制：不算饱和 */
        d = d_rate;

        if (ready) {
            if (sat_abs) {
                /* 真饱和：积分回写，等于"已经被执行到哪儿就从哪儿继续"，
                 * 下一拍退出限幅立即恢复线性，不用等 2 秒。 */
                s_spd_int = d - d_ff - p_term;
            } else if (sat_rate) {
                /* 只是速率被限：撤销本拍积分即可，绝不能回写。
                 *
                 * 回写在这里是错的：150->450 时 d_ff 一步跳 +0.085，而输出
                 * 只能按 0.002/ms 爬，40ms 内 d 远小于 d_ff，回写会把积分
                 * 压成 -0.05（下限）。等输出爬到 d_ff 时，积分还欠着 -0.05，
                 * 反而把占空比拉低 —— 冲上去又掉下来。
                 * 撤销本拍增量则保持上一段的稳态积分不动，交接自然。 */
                s_spd_int -= dint;
            }
        }

        /* 数值兜底，防止浮点漂移把积分带到荒谬的量级 */
        if (s_spd_int < -0.05f) s_spd_int = -0.05f;
        if (s_spd_int > 0.35f)  s_spd_int = 0.35f;

        s_duty_target = d;
        s_duty        = d;          /* 速度环直接输出，不再走缓升 */
        DRV_SetDuty(s_duty);
    } else if (s_duty < s_duty_target) {
        /* ---- 开环：维持原来的软起动 ---- */
        s_duty += DUTY_RAMP_PER_MS;
        if (s_duty > s_duty_target) s_duty = s_duty_target;
        DRV_SetDuty(s_duty);
    }

    /* ---- 开环：按电频率自己走步 ---- */
    if (g_mode == MODE_OPENLOOP) {
        uint32_t now = TIME_Micros();
        if ((int32_t)(now - s_ol_next_us) >= 0) {
            s_ol_step = (uint8_t)((s_ol_step + 1u) % 6u);
            DRV_ApplyStep(s_ol_step);

            /* 每 500ms 抬一次电频率，直到上限 */
            if ((uint32_t)(HAL_GetTick() - s_ramp_tick) >= 500u) {
                s_ramp_tick = HAL_GetTick();
                if (s_elec_hz < OL_ELEC_HZ_END) {
                    s_elec_hz += OL_ELEC_HZ_STEP;
                }
            }
            s_ol_next_us = now + (uint32_t)(1000000.0f / (6.0f * s_elec_hz));
        }
    }
}

/* ==========================================================================
 *                             启停控制
 * ========================================================================== */

static void motor_start(mode_e m)
{
    uint8_t raw;

    /* 先置 STOP 再判断。
     * 两个原因：
     *   1) 20kHz 的电流环在中断里跑，如果 g_mode 还停在 MODE_TORQUE，
     *      标定期间它会按旧目标往占空比上顶，把零点标成"有电流"的状态；
     *   2) 任何一条检查没过就直接返回，此时绝不能还按旧模式继续跑。 */
    g_mode        = MODE_STOP;
    s_duty        = 0.0f;
    s_duty_target = 0.0f;
    s_trq_int     = 0.0f;
    s_pos_braking = 0;
    s_arr_latched  = 0u;   /* 上一段的到位锁存作废，别让它在新一段开头继续打印 */
    s_oc_fast     = 0;
    s_ipk         = 0.0f;
    DRV_SetDuty(0.0f);
    DRV_Coast();

    ADC_GetSample(&s_smp);

    if (DRV_IsFault()) {
        printf("[启动失败] FAULT 为低, 驱动芯片在报故障\r\n");
        return;
    }
    if (s_smp.vbus < VBUS_MIN_V || s_smp.vbus > VBUS_MAX_V) {
        printf("[启动失败] 母线 %.2fV 超出 %.0f~%.0fV\r\n",
               s_smp.vbus, VBUS_MIN_V, VBUS_MAX_V);
        return;
    }

    raw = Hall_ReadRaw();
    /* 霍尔闭环 / 位置 / 力矩都要靠霍尔换相，非法状态直接拒绝启动 */
    if (m != MODE_OPENLOOP && (raw == 0u || raw == 7u)) {
        printf("[启动失败] 霍尔状态非法 %u%u%u, 检查霍尔供电/上拉/线序\r\n",
               (raw >> 2) & 1u, (raw >> 1) & 1u, raw & 1u);
        return;
    }

    s_duty        = 0.0f;
    s_duty_target = (m == MODE_HALL)   ? DUTY_TARGET_HALL
                  : (m == MODE_POS)    ? 0.0f
                  : (m == MODE_TORQUE) ? 0.0f : DUTY_TARGET_OL;
    s_elec_hz     = OL_ELEC_HZ_START;
    s_ramp_tick   = HAL_GetTick();
    s_spd_int     = 0.0f;
    Hall_Reset();

    /* 关键：先关管，否则从开环切到闭环时（上一个模式还在 PWM），
     * 标定会把正在流动的相电流当成"零点"记下来，之后所有电流读数
     * 都整体偏掉几安 -- 实测偏到 -5~+7A，正好对得上"相电流 7A 而母线只有 0.2A"。 */
    DRV_Coast();
    TIME_DelayUs(20000);            /* 等续流电流衰减到 0 */

    DRV_Enable();
    /* 唤醒 + 电流放大器建立需要时间。原来只等 20ms 就标定，
     * 实测标出来的零点还偏 0.7~1.8A（放大器输出还没稳到 1.65V 中点）。
     * 放大到 100ms 再标。 */
    TIME_DelayUs(100000);

    if (DRV_IsFault()) {
        DRV_Disable();
        printf("[启动失败] 使能后 FAULT 仍为低, 已自动断电\r\n");
        return;
    }

    /* 关键：DRV8353 在 ENABLE=0 时处于 sleep，三路电流放大器是关断的，
     * 输出不是 1.65V 中点而是 0V。上电时那次标定等于把 0V 当成零点，
     * 一旦使能驱动器，中点跳到 1.65V，三相就会凭空读出 +165A。
     * 所以必须在"已使能 + 占空比 0 + 电机静止"这个真实的零电流状态下重标一次。 */
    ADC_CalibrateOffset(ADC_CAL_DEFAULT_N);

    /* 零点可信度检查 -- 上一版完全没有这一步。
     * 垃圾零点会一路带进电流环和保护，表现为"母线只有 0.2A 却报相电流过大"。
     * 现在标定不可信、或者零点明显不在中点，直接拒绝启动。 */
    {
        float    off_v[3];
        uint16_t sp[3], sg[3];
        uint8_t  plausible = 0u, rail = 0u;
        ADC_GetCalInfo(off_v, sp, &plausible);
        ADC_GetCalNoise(sg, &rail);

        printf("[标定] 使能后零点电压: IA=%.3fV IB=%.3fV IC=%.3fV (应≈1.65V)\r\n",
               off_v[0], off_v[1], off_v[2]);
        printf("[标定] 噪声 σ=%u/%u/%u 计数  峰峰值=%u/%u/%u 计数  贴轨拍数=%u\r\n",
               sg[0], sg[1], sg[2], sp[0], sp[1], sp[2], (unsigned)rail);
        /* 噪声折算成电流打出来，免得每次都要自己按 LSB 换算 */
        printf("[标定] 噪声折合相电流 σ=%.2f/%.2f/%.2f A\r\n",
               ADC_CountsToAmp(sg[0]), ADC_CountsToAmp(sg[1]), ADC_CountsToAmp(sg[2]));

        if (rail > 0u) {
            printf("[标定] >> 有 %u 拍被判为贴轨：放大器可能没建立或输入断线\r\n",
                   (unsigned)rail);
        }

        if (!plausible) {
            DRV_Disable();
            printf("[启动失败] 标定不可信：三相原始码互相差太多，或有效样本不足\r\n");
            printf("           发 E 做\"只使能\"诊断，看三相原始码是否稳定在 2000 附近\r\n");
            return;
        }

        /* ---- 按实测噪声定过流阈值 ----
         * 实测本板 5V/V 档：sigma 6A、峰峰值 15.2A（191 计数 x 79.5mA）。
         * 上一版软阈值用 max(20, 6*sigma_filt)，而 6*sigma_filt 只有 13A，
         * 比固定值 20A 还小 -> 自适应等于没写，软阈值仍停在 20A，
         * 于是"噪声峰值 15A + 换相瞬态"就能误停机，而真电流只有 0.8A。
         * 现在软阈值按峰峰值定，并且判据改为"连续超限"。 */
        {
            float sg_a = ADC_CountsToAmp(sg[0]);
            float sa = ADC_CountsToAmp(sg[1]);
            float sc = ADC_CountsToAmp(sg[2]);
            if (sa > sg_a) sg_a = sa;
            if (sc > sg_a) sg_a = sc;

            float pp_a = ADC_CountsToAmp(sp[0]);
            float pb = ADC_CountsToAmp(sp[1]);
            float pc = ADC_CountsToAmp(sp[2]);
            if (pb > pp_a) pp_a = pb;
            if (pc > pp_a) pp_a = pc;

            float hard = IPHASE_HARD_A;
            float soft = IPHASE_MAX_A;
            if (OC_HARD_NOISE_K * sg_a > hard) hard = OC_HARD_NOISE_K * sg_a;
            if (OC_SOFT_PP_K * pp_a   > soft) soft = OC_SOFT_PP_K * pp_a;

            printf("[保护] 噪声 σ=%.2fA 峰峰值=%.2fA；过流阈值 硬%.1fA(瞬时) / "
                   "软%.1fA(连续%ums)\r\n",
                   sg_a, pp_a, hard, soft, (unsigned)OC_SOFT_HOLD_MS);

            if (hard > OC_HARD_LIMIT_A || soft > OC_SOFT_LIMIT_A) {
                DRV_Disable();
                printf("[启动失败] 噪声太大（σ=%.2fA 峰峰值=%.2fA），过流阈值要抬到 "
                       "硬%.1fA / 软%.1fA 才不误动作，\r\n", sg_a, pp_a, hard, soft);
                printf("           已超过上限 %.0fA / %.0fA -- 这种状态下电流保护等于没有。\r\n",
                       OC_HARD_LIMIT_A, OC_SOFT_LIMIT_A);
                printf("           解决：拆 R47 换 20V/V 档（同样噪声折合电流降到 1/4，量程 ±41A 够用）\r\n");
                return;
            }

            s_oc_hard_a = hard;
            s_oc_soft_a = soft;
            s_oc_hold  = 0u;
        }
        for (uint8_t i = 0; i < 3u; i++) {
            if (off_v[i] < ADC_MID_LO_V || off_v[i] > ADC_MID_HI_V) {
                DRV_Disable();
                printf("[启动失败] 第%c相零点 %.3fV 不在 %.2f~%.2fV 内\r\n",
                       (char)('A' + i), off_v[i], ADC_MID_LO_V, ADC_MID_HI_V);
                printf("           电流放大器没建立 / 3.3V 参考没起来 / 通道损坏\r\n");
                return;
            }
        }
    }

    HAL_Delay(50);
    ADC_GetSample(&s_smp);
    printf("[标定] 标定后静止读数: IA=%.3fA IB=%.3fA IC=%.3fA (应接近 0)\r\n",
           s_smp.iout_a, s_smp.iout_b, s_smp.iout_c);

    if (m == MODE_HALL) {
        /* 速度模式方向由目标转速的符号决定，必须在 ApplyHall 之前定死。
         * 不写这一句的话 s_dir 会沿用上一次位置/力矩模式留下的值，
         * 表现为“一进速度模式就往反方向加速”，转速环还认为自己在追 300rpm。 */
        s_spd_dir    = (s_spd_target >= 0.0f) ? 1 : -1;
        s_spd_ref    = 0.0f;
        s_spd_rev_ms = HAL_GetTick();
        DRV_SetDirection(s_spd_dir);
    }

    if (m == MODE_TORQUE) {
        s_trq_int = 0.0f;
        DRV_SetDirection(s_trq_dir);
    }

    if (m == MODE_POS) {
        /* 按目标位置决定初始方向 */
        int32_t perr0 = s_pos_target - Hall_GetCount();
        s_pos_dir  = (perr0 >= 0) ? 1 : -1;
        DRV_SetDirection(s_pos_dir);
        s_pos_int  = 0.0f;
        s_pos_best = (perr0 >= 0) ? perr0 : -perr0;
        s_pos_ok_ms = HAL_GetTick();
        s_pos_braking = 0;
    }

    if (m == MODE_OPENLOOP) {
        s_ol_step    = 0u;
        s_ol_next_us = TIME_Micros();
        DRV_ApplyStep(0u);
        printf("[运行] 开环六步启动, 电频率 %.0f->%.0fHz\r\n",
               OL_ELEC_HZ_START, OL_ELEC_HZ_END);
    } else {
        /* 关键: 静止时没有霍尔跳变, 必须先按当前扇区通电, 电机才动得起来 */
        DRV_ApplyHall(raw);
        printf("[运行] 霍尔闭环启动, 当前霍尔=%u%u%u\r\n",
               (raw >> 2) & 1u, (raw >> 1) & 1u, raw & 1u);
    }

    g_mode = m;
    HAL_GPIO_WritePin(LED_G_PORT, LED_G_PIN, GPIO_PIN_RESET);   /* 绿灯亮 */
    HAL_GPIO_WritePin(LED_R_PORT, LED_R_PIN, GPIO_PIN_SET);
}

static void motor_stop(const char *why)
{
    if (g_mode == MODE_STOP) {
        return;
    }
    g_mode = MODE_STOP;
    s_duty = 0.0f;
    s_duty_target = 0.0f;
    s_trq_int = 0.0f;
    s_pos_braking = 0;
    DRV_Disable();                  /* 先关管，再断 EN */

    /* 停机顺便把霍尔计数器清零：这样"按 KEY2 -> 手转一圈 -> 读 E"就是
     * 极对数标定流程，E / 6 = 极对数（必须只朝一个方向转）。 */
    Hall_Reset();

    printf("[停机] 原因: %s\r\n", why);
    /* 停机现场：分清"真过流"和"噪声误动作"，不然每次都只能猜。
     * 相电流是滤波值，s_ipk 是峰值保持，duty 是当时的占空比。 */
    printf("       现场: IA=%.2f IB=%.2f IC=%.2f A | 峰值保持=%.2fA | duty=%.0f%% | "
           "IBUS=%.2fA | 阈值 硬%.1f/软%.1fA 连续%ums\r\n",
           s_i_pub[0], s_i_pub[1], s_i_pub[2], s_ipk,
           s_duty * 100.0f, s_smp.ibus, s_oc_hard_a, s_oc_soft_a,
           (unsigned)OC_SOFT_HOLD_MS);
    /* 再发一条机器可读的停机事件：上位机（尤其是自动测试）靠它判断
     * "是保护动作停的"还是"还在跑"，不能只靠解析中文 printf。 */
    PROTO_Event(9, "stop");
    HAL_GPIO_WritePin(LED_G_PORT, LED_G_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(LED_R_PORT, LED_R_PIN, GPIO_PIN_RESET);   /* 红灯亮 */
}

/* ==========================================================================
 *                              按键 / LED
 * ========================================================================== */

static void bsp_led_key_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    KEY_LED_GPIO_CLK_ENABLE();

    /* LED 低电平点亮，初始全灭 */
    HAL_GPIO_WritePin(LED_R_PORT, LED_R_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(LED_G_PORT, LED_G_PIN, GPIO_PIN_SET);
    gpio.Pin   = LED_R_PIN | LED_G_PIN;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOF, &gpio);

    gpio.Pin  = KEY0_PIN | KEY1_PIN | KEY2_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOE, &gpio);
}

/* 上电提示：绿灯闪 3 下。串口看不到东西时，靠这个判断程序跑没跑起来。
 * 看到闪 3 下还不通串口 -> 问题在 USART3 接线/跳线，不在程序。 */
static void bsp_boot_signal(void)
{
    for (uint8_t i = 0; i < 3u; i++) {
        HAL_GPIO_WritePin(LED_G_PORT, LED_G_PIN, GPIO_PIN_RESET);
        HAL_Delay(120);
        HAL_GPIO_WritePin(LED_G_PORT, LED_G_PIN, GPIO_PIN_SET);
        HAL_Delay(120);
    }
}

static void btn_scan(void)
{
    for (uint8_t i = 0; i < 3u; i++) {
        uint8_t raw = (HAL_GPIO_ReadPin(s_btn[i].port, s_btn[i].pin) == GPIO_PIN_SET) ? 1u : 0u;

        if (raw != s_btn[i].last_raw) {
            s_btn[i].last_raw = raw;
            s_btn[i].cnt = 0;
            continue;
        }
        if (s_btn[i].cnt < 5u) {
            s_btn[i].cnt++;
            continue;
        }
        if (raw != s_btn[i].stable) {
            s_btn[i].stable = raw;
            if (raw == 0u) {                    /* 按下沿 */
                if (i == 0u)      motor_start(MODE_OPENLOOP);
                else if (i == 1u) motor_start(MODE_HALL);
                else              motor_stop("按键停机");
            }
        }
    }
}

/* ==========================================================================
 *                             1Hz 数据打印
 * ========================================================================== */

/* 取上报用相电流；驱动器没使能时返回全 0。
 *
 * 原来这里直接取 s_i_pub —— 那是 0.4ms 滑动平均的一个单点快照，遥测发出去之后
 * 外部绘图工具画出来的电流就是一条乱跳的线。改成取 1.6ms 的慢速滑动平均。
 *
 * 1.6ms 远短于一个霍尔状态（300rpm 时 8.3ms、150rpm 时 16.7ms），
 * 所以 3.2 的“按霍尔状态分组求均值”不会被抹平。
 * 电流环和软件保护仍然走 ADC_GetPhaseCurrents() 的 0.4ms 那一份，延迟没被拖慢。 */
static void read_currents_now(float *ia, float *ib, float *ic)
{
    if (!DRV_IsEnabled()) {
        *ia = *ib = *ic = 0.0f;
        return;
    }
    ADC_GetPhaseCurrentsSlow(ia, ib, ic);
}



/* ==========================================================================
 *  霍尔 / 电流异常诊断（只打印，不改任何控制量）
 *
 *  2026-12-09 10:33 的 4.2 实测：450rpm 段转速读数掉到 373rpm（正常 453），
 *  掉完又跳回；同一批原始帧里 pos 增量全程正常（9~10 count/帧，与真实
 *  边沿率 453.75rpm 吻合），说明转子没掉速，是"读数"错了。
 *
 *  再看相电流：凹坑前后约 600ms，相电流从 0.8A 塌到 ~0.15A（只剩噪声，
 *  符号还在乱跳），转速凹坑正好发生在电流恢复的那一刻。两次运行
 *  （103305 / 103330）都是这个先后关系。
 *
 *  所以要盯的是电流/ADC 这条链，不是霍尔状态机：把真实/快/慢三份电流、
 *  共模、驱动器状态、霍尔 6 边沿窗口的 6 个间隔一次打全，下次跑就能定位。
 *
 *  触发条件（满足任一且连续 200ms 才确认；打印限流 300ms 一行）：
 *   1) 电机在跑、占空比 >= 0.12，但相电流峰值 < 0.25A（电流塌陷）
 *   2) 霍尔窗口 6 个间隔的离散度 > 25%（某个间隔被拉长/压短）
 *      正常离散度 < 10%（霍尔片贴装误差 ±1~2 度）
 *
 *  ---------------------------------------------------------------------------
 *  2026-12-09 修订（本版）
 *  ---------------------------------------------------------------------------
 *  a) 离散度只在 cycle_fill == 6 时才算。s_dt[] 没填的槽位是 0，直接参与
 *     计算会让 dmin=0、davg 被拉小，离散度虚高到接近 100% —— 每次
 *     motor_start 之后 6 个边沿以内必然误报。
 *  b) 增加 rf/av/sp/sn/rt/bd 六个字段。rt = since_us / 窗口最大间隔，直接
 *     对应 bsp_hall.c 里 `since > ref + ref/4` 那个 25% 门槛：若 dt 平稳而
 *     rt 在 125 附近反复穿越，说明是这条 since 上界在压读数，不是转子掉速。
 *     bd 是用同一次 since_us 折算出的转速上界。
 *  c) 增加 why=C/H/B/R（塌陷/离散/两者/恢复），并要求连续 2 拍才确认，
 *     避免单拍毛刺误报。
 *  d) 打印限流 300ms。fputc 走 HAL_UART_Transmit(...,1,100) 是逐字节阻塞的，
 *     115200 下 86.8us/字符，本行约 215 字符 = 18.7ms 阻塞。原来 100ms 一行
 *     等于 18% 的时间 1kHz 控制（含过流/故障保护）不跑，足以自己制造出
 *     "占空比在跑但电流塌陷"。采样仍 100ms，只限制打印。
 *
 *  字段含义（按打印顺序）：
 *     d       实际占空比
 *     en/f    DRV 使能 / nFAULT（1 = 有故障）
 *     ocf     中断级瞬时过流标志
 *     r       Hall_GetSpeedRpm() 原值，未滤波
 *     bd      用同一次 since_us 折算的转速上界
 *     I32     32 点滑动平均（1.6ms，遥测 / 3.2 用），单位 mA
 *     I8      8 点滑动平均（0.4ms，电流环 / 软件保护用），单位 mA
 *     Ir      同一拍瞬时值（未滤波），单位 mA
 *     cm      (a+b+c)/3 共模，单位 mA；稳定偏离 0 说明三路零点整体漂移
 *     h/st/ap 霍尔原始值 / 状态机步号 / 实际施加的换相步（反转时 st≠ap）
 *     fl      cycle_fill；< 6 时 rf / av / sp / rt 都无意义
 *     dt      最近 6 个被接受的边沿间隔，单位 us
 *     rf      窗口最大间隔；av 均值；sp 离散度 (max-min)/avg
 *     sn      距上一个被接受边沿的时间，单位 us
 *     rt      sn/rf 的百分比；> 125 即越过 bsp_hall.c 的 25% 门槛
 * ========================================================================== */
static void task_hall_diag(void)
{
    /* 采样 100ms 一拍（便宜）；打印另有限流，见 DIAG_REPEAT_MS */
    static uint32_t s_next      = 0u;
    static uint32_t s_last_tx   = 0u;
    static uint8_t  s_hit       = 0u;   /* 连续命中拍数 */
    static uint8_t  s_armed     = 0u;   /* 1 = 异常已确认并打印过，等恢复 */

    #define DIAG_CONFIRM_N  2u          /* 连续 2 拍（200ms）才确认，滤单拍毛刺 */
    /* 重复打印间隔 1000ms（原来 300ms）。
     * 本行约 215 字符，fputc 是逐字节阻塞的，115200 下 86.8us/字符 = 18.7ms。
     * 300ms 一行等于 6% 的时间 1kHz 环路（含过流/故障保护）停着 —— 诊断本身
     * 就在制造抖动。1 秒一行降到 1.9%。 */
    #define DIAG_REPEAT_MS  1000u
    /* 塌陷判据改成相对量（2026-12-09）。
     * 原先是绝对阈值 peak < 0.25A，但无载 450rpm 稳态相电流本来就只有
     * 0.03~0.05A（16:44 实测 I32 = -45/21/23 mA），于是每秒误报一行 why=C，
     * 每行 18.7ms 阻塞 —— 诊断自己在扰动环路。
     * 现在的判据："占空比明显高于该转速应有的值，电流却仍然接近 0"，
     * 只有电压没变成电流（断相 / 驱动没真开通 / 采样掉线）才会成立。 */
    #define DIAG_COLLAPSE_A     0.15f   /* 电流仍低于此值才算"没电流" */
    #define DIAG_COLLAPSE_DK    1.5f    /* 占空比超过期望值的倍数 */
    #define DIAG_COLLAPSE_DB    0.02f   /* 再加这么多绝对余量 */
    /* 离散度阈值 70%（原来 25%）。
     * 25% 是照"霍尔片贴装误差 ±1~2 度"定的，但这台电机不是这个量级：
     * 2026-12-09 实测 450rpm 稳态 dt=4500/6800/4950/5000/6600/5250，
     * 每个电周期固定两段偏长，离散度稳定在 41%~45%，属于电角度几何
     * 不对称，不是振荡、也不是丢边沿 —— 用 25% 会一直误报。
     * 真正的丢边沿会让单个间隔接近 2 倍，离散度 >100%，70% 才是有意义的门槛。 */
    #define DIAG_SPREAD_PCT 70u

    float ia, ib, ic;
    float ra, rb, rc;
    float peak;
    float bnd = 0.0f;
    hall_diag_t hd;
    uint32_t now = HAL_GetTick();
    uint32_t dmin, dmax, dsum, davg = 0u, spread = 0u, ref = 0u, rt = 0u, sn;
    uint8_t  i, collapse, hallbad;
    char     why;

    if ((int32_t)(now - s_next) < 0) {
        return;
    }
    s_next = now + 100u;

    /* 只在"真的在跑"的时候判断。停机/占空比过低时电流本来就小，
     * 用塌陷判据会满屏误报。 */
    if (g_mode == MODE_STOP || s_duty < 0.12f) {
        s_hit   = 0u;
        s_armed = 0u;
        return;
    }

    read_currents_now(&ia, &ib, &ic);       /* 32 点，1.6ms */
    peak = fabsf(ia);
    if (fabsf(ib) > peak) { peak = fabsf(ib); }
    if (fabsf(ic) > peak) { peak = fabsf(ic); }

    Hall_GetDiag(&hd);

    /* 只统计已经填过的槽位。未填的槽位是 0，算进去会让 dmin=0、
     * 离散度虚高到接近 100%，起步后必然误报。 */
    dmin = 0xFFFFFFFFu;
    dmax = 0u;
    dsum = 0u;
    for (i = 0u; i < 6u; i++) {
        if (i < hd.cycle_fill) {
            uint32_t d = hd.dt[i];
            if (d < dmin) { dmin = d; }
            if (d > dmax) { dmax = d; }
            dsum += d;
        }
    }
    if (hd.cycle_fill >= 6u && dsum > 0u) {
        davg   = dsum / 6u;
        spread = (davg > 0u) ? ((dmax - dmin) * 100u / davg) : 0u;
        ref    = dmax;
    }

    /* 距上一个边沿多久，以及与窗口最大间隔的比值。
     * 这个比值直接对应 bsp_hall.c:379 的 `since > last + last/4` 门槛。 */
    sn = hd.since_us;
    if (ref > 0u) {
        rt = (sn > 1000000u) ? 999u : (sn * 100u / ref);   /* 防 uint32 溢出 */
    }
    if (sn > 0u) {
        bnd = 60000000.0f / ((float)sn * 6.0f * (float)MOTOR_POLE_PAIRS);
    }

    /* 两条异常 */
    {
        float kv_d  = 24.0f / ((s_smp.vbus > 6.0f) ? s_smp.vbus : 24.0f);
        float exp_d = Hall_GetSpeedRpm(MOTOR_POLE_PAIRS) * kv_d
                      / SPEED_RPM_PER_DUTY_24V + SPEED_DUTY_OFS;
        collapse = (DRV_IsEnabled() && exp_d > 0.02f
                    && s_duty > exp_d * DIAG_COLLAPSE_DK + DIAG_COLLAPSE_DB
                    && peak < DIAG_COLLAPSE_A) ? 1u : 0u;
    }
    hallbad  = (hd.cycle_fill >= 6u && spread > DIAG_SPREAD_PCT) ? 1u : 0u;

    if (collapse || hallbad) {
        if (s_hit < 250u) { s_hit++; }
    } else {
        s_hit = 0u;
    }

    /* ---- 状态机：确认 -> 打印 -> 恢复 ---- */
    if (!s_armed) {
        if (s_hit < DIAG_CONFIRM_N) {
            return;                       /* 还没确认，不打 */
        }
        s_armed = 1u;
    } else if (!collapse && !hallbad) {
        s_armed = 0u;                     /* 恢复：打一行标记，便于对齐首尾 */
        why = 'R';
    } else if ((uint32_t)(now - s_last_tx) < DIAG_REPEAT_MS) {
        return;                           /* 异常仍在，但没到重复间隔 */
    }

    if (collapse && hallbad)      { why = 'B'; }
    else if (collapse)            { why = 'C'; }
    else                          { why = 'H'; }

    /* 瞬时值必须在打印前取，ADC_GetPhaseRaw 给的是与 I8 同一拍的快照 */
    ADC_GetPhaseRaw(&ra, &rb, &rc);

    s_last_tx = now;

    printf("[D]%lu why=%c d=%.3f en=%u f=%u ocf=%u r=%.1f bd=%.1f"
           " | I32=%d/%d/%d I8=%d/%d/%d Ir=%d/%d/%d cm=%+d"
           " | h=%u st=%d ap=%u fl=%u"
           " | dt=%lu/%lu/%lu/%lu/%lu/%lu rf=%lu av=%lu sp=%lu sn=%lu rt=%lu\r\n",
           (unsigned long)now, why,
           (double)s_duty,
           DRV_IsEnabled() ? 1u : 0u,
           DRV_IsFault()   ? 1u : 0u,
           s_oc_fast       ? 1u : 0u,
           (double)Hall_GetSpeedRpm(MOTOR_POLE_PAIRS),
           (double)bnd,
           (int)(ia * 1000.0f), (int)(ib * 1000.0f), (int)(ic * 1000.0f),
           (int)(s_i_pub[0] * 1000.0f), (int)(s_i_pub[1] * 1000.0f),
           (int)(s_i_pub[2] * 1000.0f),
           (int)(ra * 1000.0f), (int)(rb * 1000.0f), (int)(rc * 1000.0f),
           (int)(ADC_GetCommonMode() * 1000.0f),
           (unsigned)hd.raw, (int)hd.step, (unsigned)DRV_GetStep(),
           (unsigned)hd.cycle_fill,
           (unsigned long)hd.dt[0], (unsigned long)hd.dt[1],
           (unsigned long)hd.dt[2], (unsigned long)hd.dt[3],
           (unsigned long)hd.dt[4], (unsigned long)hd.dt[5],
           (unsigned long)ref, (unsigned long)davg,
           (unsigned long)spread, (unsigned long)sn, (unsigned long)rt);
}


/* FOC 预研探针：1kHz 采样，只读，不改任何控制量。
 *
 * 窗口 = 相邻两次发布之间的 6 个霍尔边沿 = 一个电周期 = 6 个完整的换相状态。
 * 窗口对齐到边沿（复位和发布都发生在边沿上），所以每个状态都攒满一整个
 * 状态间隔的样本，不会出现"首尾两个状态只采到一半"的问题。
 *
 * 状态编号跟着霍尔边沿走：正转每边沿 +1、反转 -1，对 6 取模。
 *
 * 取数用 32 点滑动平均（1.6ms），不用 s_i_pub 的 8 点（0.4ms）：
 * 8 点时单相噪声 σ=0.43A，Clarke 后 |i| 的纯噪声平均就有 0.44A，和真实
 * 电流同量级 —— FW 2.8 实测 0.44/0.04/1.16 与纯噪声理论 0.440/0.050/1.06
 * 逐位吻合，量到的是噪声。32 点后单相 σ=0.21A。
 *
 * 注意 ADC_ResetSlowAvg() 在每次换相时都会清空这个缓冲（见 main.c 换相
 * 处，为的是不让 1.6ms 窗口跨霍尔状态），所以换相后 1.6ms 内均值是"半满"
 * 的，噪声偏大（sfill≈20 时 0.27A）。这一段不能跳过：它正好是换相后的
 * 电流恢复期，跳过等于把要量的换相跌落从样本里挖掉。
 * 分组之后每组 ~16 个样本里只有 ~1.6 个是半满的，对组均值的噪声影响可忽略。 */
static void task_foc_probe(void)
{
    if (g_mode != MODE_HALL && g_mode != MODE_POS) {
        s_foc_acc.armed = 0u;
        s_foc_res.valid = 0u;        /* 停机就把旧结果作废，免得一直重打 */
        return;
    }

    /* DRV_EN=0 时三路电流放大器是关断的，读数是悬空噪声，不能采进窗口，
     * 否则会算出一个假的 0% 波动。 */
    if (!DRV_IsEnabled()) {
        s_foc_acc.armed = 0u;
        s_foc_res.valid = 0u;
        return;
    }

    float ia, ib, ic;
    ADC_GetPhaseCurrentsSlow(&ia, &ib, &ic);

    if (ia == 0.0f && ib == 0.0f && ic == 0.0f) {
        return;                      /* 缓冲刚被换相清空（sfill=0），这一拍跳过 */
    }

    /* Clarke（等幅值） */
    float ialpha = (2.0f * ia - ib - ic) * (1.0f / 3.0f);
    float ibeta  = (ib - ic) * (1.0f / 1.7320508f);
    float imag   = sqrtf(ialpha * ialpha + ibeta * ibeta);

    /* Park：角度直接用 est.elec_deg（扇区标定后的绝对电角度）。
     *
     * 原来用 pos_f x 60 度，有两个问题：
     *  1) pos_f 的每个 count 被当成 60 度，而实际扇区宽度是 45~78 度
     *     （实测 max/min = 1.51），带 +-20 度系统误差；
     *  2) pos_f 的起点与 step 没有固定关系（取决于启动瞬间的霍尔状态），
     *     每次上电偏移都不同，Id/Iq 的分离会随上电位置变化。
     * elec_deg 由 step + 扇区内角度算出，这两条都不存在。
     *
     * 注意：elec_deg 的零点只是"换相步 0 的边界"，不等于转子磁极 d 轴。
     * d 轴对齐要单独做一次（给 Id 电流看转子停在哪），这里的角度是
     * "相对电角度"——用来观察 Id/Iq 是否解耦已经够用。 */
    hall_est_t est;
    Hall_GetEst(&est);
    float th = est.elec_deg * 0.0174532925f;    /* 度 -> 弧度 */
    float c  = cosf(th);
    float s  = sinf(th);
    float id = ialpha * c + ibeta * s;
    float iq = -ialpha * s + ibeta * c;

    /* ---- 找边沿，维护六个换相状态的分组 ---- */
    int32_t ccount = Hall_GetCount();
    int32_t dcnt   = ccount - s_foc_acc.last_count;

    if (dcnt != 0) {
        if (!s_foc_acc.armed) {
            /* 第一次见到边沿：以它为起点重新开始累积 */
            s_foc_acc.armed  = 1u;
            s_foc_acc.bucket = 0u;
            s_foc_acc.edges  = 0u;
            for (uint8_t k = 0; k < 6u; k++) {
                s_foc_acc.n[k]        = 0u;
                s_foc_acc.imag_sum[k] = 0.0f;
                s_foc_acc.iq_sum[k]   = 0.0f;
                s_foc_acc.id_sum[k]   = 0.0f;
            }
            s_foc_acc.est_ok = 0u;
            s_foc_acc.total  = 0u;
        } else {
            /* 桶偏移和边沿个数必须分开算：
             * 反转时一步是 -1（模 6 写成 5），但边沿个数仍然是 1。
             * 写成同一个数的话，反转时 edges 每拍加 5，两个边沿就发一次，
             * 结果每个桶只有几个样本、nmin=0，整轮作废。 */
            uint8_t  adv = (uint8_t)(((dcnt % 6) + 6) % 6);
            uint16_t ne  = (dcnt > 0) ? (uint16_t)dcnt : (uint16_t)(-dcnt);
            if (ne > 6u) ne = 6u;
            /* 一次跳了多个边沿（转速太高，1kHz 采不过来）时按跳的数走，
             * 被跳过的状态会没有样本，那一轮 nmin<3 直接作废。 */
            s_foc_acc.bucket = (uint8_t)((s_foc_acc.bucket + adv) % 6u);
            s_foc_acc.edges  = (uint16_t)(s_foc_acc.edges + ne);

            if (s_foc_acc.edges >= 6u) {
                /* 走满一个电周期 -> 发布六个状态的均值 */
                float mx = 0.0f, mn = 1.0e30f, sum = 0.0f;
                uint16_t nmin = 0xFFFFu, nmax = 0u;
                for (uint8_t k = 0; k < 6u; k++) {
                    float fn = (float)s_foc_acc.n[k];
                    s_foc_res.imag[k] = (fn > 0.0f) ? (s_foc_acc.imag_sum[k] / fn) : 0.0f;
                    if (s_foc_acc.n[k] < nmin) nmin = s_foc_acc.n[k];
                    if (s_foc_acc.n[k] > nmax) nmax = s_foc_acc.n[k];
                    sum += s_foc_res.imag[k];
                    if (s_foc_res.imag[k] > mx) mx = s_foc_res.imag[k];
                    if (s_foc_res.imag[k] < mn) mn = s_foc_res.imag[k];
                }
                if (mn > mx) mn = mx;              /* 六个都 0 时兜底 */
                s_foc_res.span    = mx - mn;
                s_foc_res.rip     = (mx > 0.05f) ? ((mx - mn) / mx * 100.0f) : 0.0f;
                s_foc_res.imag_avg = sum / 6.0f;
                s_foc_res.nmin    = nmin;
                s_foc_res.nmax    = nmax;
                s_foc_res.total   = s_foc_acc.total;
                if (s_foc_acc.total > 0u) {
                    float ftot = (float)s_foc_acc.total;
                    s_foc_res.iq_avg = (s_foc_acc.iq_sum[0] + s_foc_acc.iq_sum[1] +
                                        s_foc_acc.iq_sum[2] + s_foc_acc.iq_sum[3] +
                                        s_foc_acc.iq_sum[4] + s_foc_acc.iq_sum[5]) / ftot;
                    s_foc_res.id_avg = (s_foc_acc.id_sum[0] + s_foc_acc.id_sum[1] +
                                        s_foc_acc.id_sum[2] + s_foc_acc.id_sum[3] +
                                        s_foc_acc.id_sum[4] + s_foc_acc.id_sum[5]) / ftot;
                    s_foc_res.est_pct = (uint16_t)((uint32_t)s_foc_acc.est_ok * 100u /
                                                   s_foc_acc.total);
                }
                s_foc_res.err_max_deg = est.err_max_deg;
                /* 每组至少 3 个样本才算数，否则这一轮作废 */
                s_foc_res.valid = (nmin >= 3u) ? 1u : 0u;

                /* 复位，开始下一轮（当前这一拍属于新的第 0 个状态） */
                for (uint8_t k = 0; k < 6u; k++) {
                    s_foc_acc.n[k]        = 0u;
                    s_foc_acc.imag_sum[k] = 0.0f;
                    s_foc_acc.iq_sum[k]   = 0.0f;
                    s_foc_acc.id_sum[k]   = 0.0f;
                }
                s_foc_acc.est_ok = 0u;
                s_foc_acc.total  = 0u;
                s_foc_acc.edges  = 0u;
                s_foc_acc.bucket = 0u;
            }
        }
        s_foc_acc.last_count = ccount;
    }

    /* ---- 累积到当前换相状态 ---- */
    uint8_t b = s_foc_acc.bucket;
    s_foc_acc.n[b]++;
    s_foc_acc.imag_sum[b] += imag;
    s_foc_acc.iq_sum[b]   += iq;
    s_foc_acc.id_sum[b]   += id;
    s_foc_acc.est_ok     += est.valid;
    s_foc_acc.total++;
}


static void task_report(void)
{
    hall_info_t h;
    Hall_GetCopy(&h);

    /* 实时电平：不看中断有没有来，直接读三个引脚。
     * 用它和 h.raw（中断/轮询记下来的状态）对比，就能判断是"没信号"还是"中断没触发"：
     *   live 在变、E 不涨 -> 边沿没进中断（EXTI/NVIC 问题）
     *   live 一直 111     -> 霍尔没供电或没接 */
    uint8_t live = Hall_ReadRaw();

    const char *state = (g_mode == MODE_STOP) ? " STOP"
                      : ((g_mode == MODE_HALL) ? " HALL"
                      : ((g_mode == MODE_POS)  ? " POS" : " OPEN"));

    /* 位置模式额外带出 位置/目标，方便看收敛过程 */
    char posbuf[32];
    if (g_mode == MODE_POS) {
        snprintf(posbuf, sizeof(posbuf), " pos=%ld/%ld",
                 (long)Hall_GetCount(), (long)s_pos_target);
    } else {
        posbuf[0] = '\0';
    }

    /* 角度估计诊断：只在位置模式打印，避免污染其它模式的日志。
     * err_max_deg 是关键指标 —— 每个边沿处外推偏了多少，运行以来取最大。
     * 它要是一直远小于 5 度，角度估计才撑得起 5 度的定位精度；
     * 要是减速段能跑到十几度，就说明外推在减速时不可靠，不能进控制。 */
    if (g_mode == MODE_POS) {
        hall_est_t est;
        Hall_GetEst(&est);
        printf("[角度估计] count=%ld pos_f=%.3f elec=%.1f度 valid=%u 本段已走=%.1f度 | "
               "外推偏差 最近=%.1f度 最大=%.1f度 | 扇区%s w=%.2f/%.2f/%.2f/%.2f/%.2f/%.2f\r\n",
               (long)est.count, est.pos_f, est.elec_deg, est.valid, est.frac_deg,
               est.err_deg, est.err_max_deg,
               est.sector_cal ? "已标定" : "未标定",
               est.sector_w[0], est.sector_w[1], est.sector_w[2],
               est.sector_w[3], est.sector_w[4], est.sector_w[5]);
    }

        if (s_arr_latched) {
            /* 到位瞬间的读数。pos_f≈目标属预期，只能说明到达点准；
             * 过转量看这个间隔：到位越快，滑行越远（滑行 ≈ v²/2a）。 */
            printf("[到位锁存] 第%lu次 count=%ld pos_f=%.3f valid=%u 本段已走=%.1f度 | "
                   "到位平滑间隔=%luus(≈%.1frpm) 速度环读数=%.1frpm\r\n",
                   (unsigned long)s_arr_seq, (long)s_arr_count, s_arr_pos_f,
                   s_arr_valid, s_arr_frac, (unsigned long)s_arr_period,
                   (s_arr_period > 0u) ? (2500000.0f / (float)s_arr_period) : 0.0f,
                   s_arr_rpm);
        }

    if (s_foc_res.valid) {
        printf("[FOC预研] 电周期(%u拍) |i|六状态=%.2f/%.2f/%.2f/%.2f/%.2f/%.2fA "
               "跨度=%.2fA 波动=%.0f%% | |i|均值=%.2fA Iq均值=%.2fA Id均值=%.2fA | "
               "每组样本=%u~%u 角度有效=%u%% err_max=%.1f度\r\n",
               (unsigned)s_foc_res.total,
               s_foc_res.imag[0], s_foc_res.imag[1], s_foc_res.imag[2],
               s_foc_res.imag[3], s_foc_res.imag[4], s_foc_res.imag[5],
               s_foc_res.span, s_foc_res.rip,
               s_foc_res.imag_avg, s_foc_res.iq_avg, s_foc_res.id_avg,
               (unsigned)s_foc_res.nmin, (unsigned)s_foc_res.nmax,
               (unsigned)s_foc_res.est_pct, s_foc_res.err_max_deg);
    }

    /* DRV_EN=0 时 DRV8353 的三路电流放大器是关断的，SOx 高阻，
     * 这时读到的相电流是悬空噪声（实测能跳到 ±5A），不具备任何意义。
     * 直接打印 --- 比打一堆假数字更不容易误导。 */
    if (DRV_IsEnabled()) {
        float ia, ib, ic;
        read_currents_now(&ia, &ib, &ic);
        printf("VBUS=%5.2fV IBUS=%5.2fA NTC=%5.1fC | IA=%6.2f IB=%6.2f IC=%6.2f | "
               "HALL=%u%u%u 实时=%u%u%u E=%lu dir=%+d rpm=%6.1f duty=%3.0f%%%s%s%s\r\n",
               s_smp.vbus, s_smp.ibus, s_smp.temp_c,
               ia, ib, ic,
               (h.raw >> 2) & 1u, (h.raw >> 1) & 1u, h.raw & 1u,
               (live >> 2) & 1u, (live >> 1) & 1u, live & 1u,
               (unsigned long)h.edges,
               h.dir,
               Hall_GetSpeedRpm(MOTOR_POLE_PAIRS),
               s_duty * 100.0f,
               DRV_IsFault() ? " FAULT" : "", state, posbuf);
    } else {
        printf("VBUS=%5.2fV IBUS=%5.2fA NTC=%5.1fC | 相电流 --- (驱动器未使能)     | "
               "HALL=%u%u%u 实时=%u%u%u E=%lu dir=%+d rpm=%6.1f duty=%3.0f%%%s%s%s\r\n",
               s_smp.vbus, s_smp.ibus, s_smp.temp_c,
               (h.raw >> 2) & 1u, (h.raw >> 1) & 1u, h.raw & 1u,
               (live >> 2) & 1u, (live >> 1) & 1u, live & 1u,
               (unsigned long)h.edges,
               h.dir,
               Hall_GetSpeedRpm(MOTOR_POLE_PAIRS),
               s_duty * 100.0f,
               DRV_IsFault() ? " FAULT" : "", state, posbuf);
    }
}

/* ==========================================================================
 *                            串口命令
 *  P<count>  位置模式，目标为霍尔计数（可为负）  例: P720  = 输出轴正转一圈
 *  V<rpm>    速度模式，目标转速                  例: V300
 *  S         停机
 *  Z         位置计数清零（同时目标清零）
 *  ?         立即打印一次状态
 * ========================================================================== */

/* ==========================================================================
 *                      相电流噪声探针（N 命令）
 * ==========================================================================
 *
 * 为什么需要它：固件在导出前会扣掉共模 (a+b+c)/3，所以遥测里的 ia/ib/ic
 * 永远满足 a+b+c = 0 —— 用它们算通道相关性没有意义（算出来必然是
 * ab=+0.77 / bc=-0.98 这种由约束决定的假值）。要判断噪声是"每根 IOUT
 * 各自拾取"（差模）还是"地 / 3.3V 在动"（共模），必须在扣共模之前看原始码。
 *
 * 用法：
 *   停机后发 N   -> 模拟前端本底（没有开关，纯前端噪声）
 *   跑起来发 N   -> 带 PWM 的实际噪声
 *   两者一减就知道开关贡献了多少。
 *
 * 不阻塞：每 1ms 取一拍原始码，取满 200 拍（200ms）再算一次并打印，
 * 期间 1kHz 控制照常运行；只有最后那一行 printf 占约 10ms。
 *
 * 判读：
 *   |rho| < 0.2  -> 差模，各线独立拾取：加 RC / 绞线 / 缩短走线有效
 *   |rho| > 0.5  -> 共模，地或 3.3V 在动：先查回流地、去耦，RC 基本无效
 *   sigma 大小   -> 1 计数 = 0.793mV = 19.8mA（20V/V、2mOhm）
 */
#define NOISE_N_DEFAULT   200u

static uint8_t  s_nz_req = 0u;
static uint16_t s_nz_n   = NOISE_N_DEFAULT;
static uint16_t s_nz_cnt = 0u;
static uint32_t s_nz_sum[3];
static uint64_t s_nz_ss[3];
static uint64_t s_nz_sab, s_nz_sac, s_nz_sbc;
static uint16_t s_nz_mn[3], s_nz_mx[3];

static void noise_probe_start(void)
{
    s_nz_cnt = 0u;
    for (uint8_t i = 0u; i < 3u; i++) {
        s_nz_sum[i] = 0u;
        s_nz_ss[i]  = 0u;
        s_nz_mn[i]  = 0xFFFFu;
        s_nz_mx[i]  = 0u;
    }
    s_nz_sab = 0u; s_nz_sac = 0u; s_nz_sbc = 0u;
    s_nz_req = 1u;
}

static void noise_probe_tick(void)
{
    if (!s_nz_req) {
        return;
    }

    uint16_t cur[ADC_CUR_NUM], slow[ADC_SLOW_NUM];
    uint32_t v[3];
    ADC_GetRawCodes(cur, slow);
    v[0] = cur[ADC_CUR_IOUTA];
    v[1] = cur[ADC_CUR_IOUTB];
    v[2] = cur[ADC_CUR_IOUTC];

    for (uint8_t i = 0u; i < 3u; i++) {
        s_nz_sum[i] += v[i];
        s_nz_ss[i]  += (uint64_t)v[i] * (uint64_t)v[i];
        if ((uint16_t)v[i] < s_nz_mn[i]) { s_nz_mn[i] = (uint16_t)v[i]; }
        if ((uint16_t)v[i] > s_nz_mx[i]) { s_nz_mx[i] = (uint16_t)v[i]; }
    }
    s_nz_sab += (uint64_t)v[0] * (uint64_t)v[1];
    s_nz_sac += (uint64_t)v[0] * (uint64_t)v[2];
    s_nz_sbc += (uint64_t)v[1] * (uint64_t)v[2];

    if (++s_nz_cnt < s_nz_n) {
        return;
    }
    s_nz_req = 0u;

    /* 用 double：n x 4095^2 = 3.4e9 已超 float 的 24 位有效数字，
     * 平方和减均值平方这种相减在 float 下会直接变成负数（标定那处也踩过）。 */
    double inv = 1.0 / (double)s_nz_cnt;
    double m[3], sd[3];
    for (uint8_t i = 0u; i < 3u; i++) {
        m[i] = (double)s_nz_sum[i] * inv;
        double var = (double)s_nz_ss[i] * inv - m[i] * m[i];
        sd[i] = (var > 0.0) ? sqrt(var) : 0.0;
    }
    double cab = (double)s_nz_sab * inv - m[0] * m[1];
    double cac = (double)s_nz_sac * inv - m[0] * m[2];
    double cbc = (double)s_nz_sbc * inv - m[1] * m[2];
    double rab = (sd[0] > 0.0 && sd[1] > 0.0) ? cab / (sd[0] * sd[1]) : 0.0;
    double rac = (sd[0] > 0.0 && sd[2] > 0.0) ? cac / (sd[0] * sd[2]) : 0.0;
    double rbc = (sd[1] > 0.0 && sd[2] > 0.0) ? cbc / (sd[1] * sd[2]) : 0.0;

    /* ---- 共模噪声：这才是判断"差模还是共模"的正确量 ----
     *
     * 不能用 rho 判：三相电流在物理上恒满足 ia+ib+ic = 0（无中线），
     * 三条曲线天然线性相关，rho 必然出现 -0.7~-1.0 这种值。
     * 2026-12-09 17:31 就因此误判成"共模"：rho=0.14/-0.78/-0.01，
     * 但那是 A、C 两相在互相补偿，不是共模耦合。
     *
     * 正确的量是"原始码三路之和"的抖动：真电流之和恒为 0，
     * 所以 (a+b+c) 剩下的就是共模误差（含三路零点的相对差）。
     *   var((a+b+c)/3) = [Σa²+Σb²+Σc²+2(Σab+Σac+Σbc)]/(9n) - m_cm²
     */
    double sum_sq = (double)s_nz_ss[0] + (double)s_nz_ss[1] + (double)s_nz_ss[2]
                  + 2.0 * ((double)s_nz_sab + (double)s_nz_sac + (double)s_nz_sbc);
    double m_cm   = (m[0] + m[1] + m[2]) / 3.0;
    double var_cm = sum_sq / (9.0 * (double)s_nz_cnt) - m_cm * m_cm;
    double sd_cm  = (var_cm > 0.0) ? sqrt(var_cm) : 0.0;

    double sd_avg = (sd[0] + sd[1] + sd[2]) / 3.0;
    double cm_ratio = (sd_avg > 0.0) ? (sd_cm / sd_avg) : 0.0;

    printf("[噪声] n=%u duty=%.0f%% rpm=%.0f | sigma=%.0f/%.0f/%.0f 计数 = %.2f/%.2f/%.2f A | "
           "均值=%.0f/%.0f/%.0f | 共模sigma=%.0f(%.0f%%) | %s\r\n",
           (unsigned)s_nz_cnt,
           (double)(s_duty * 100.0f),
           (double)Hall_GetSpeedRpm(MOTOR_POLE_PAIRS),
           sd[0], sd[1], sd[2],
           sd[0] * 0.0198, sd[1] * 0.0198, sd[2] * 0.0198,
           m[0], m[1], m[2],
           sd_cm, cm_ratio * 100.0,
           (cm_ratio > 0.6) ? "共模为主(查地/3.3V, RC无效)" :
           (cm_ratio > 0.3) ? "混合(先查地, 再考虑RC)" : "差模为主(各线独立, RC有效)");
}

static void task_cmd(void)
{
    proto_cmd_t c = PROTO_Poll();

    switch (c.id) {
    case CMD_NONE:
        return;

    case CMD_MODE:
        switch (c.arg) {
        case PROTO_MODE_STOP:   motor_stop("串口停机");      break;
        case PROTO_MODE_OPEN:   motor_start(MODE_OPENLOOP);  break;
        case PROTO_MODE_SPEED:  motor_start(MODE_HALL);      break;
        case PROTO_MODE_POS:    motor_start(MODE_POS);       break;
        case PROTO_MODE_TORQUE: motor_start(MODE_TORQUE);    break;
        default: PROTO_Event(1, "mode must be 0..4");        break;
        }
        break;

    case CMD_SPEED:
        if (c.arg == 0) {
            /* V0 = 停机。速度环没有“目标 0”这个稳态，直接停比让 PI 干等安全。 */
            motor_stop("速度目标 0");
            break;
        }
        if (c.arg >  SPEED_RPM_ABS_MAX) c.arg =  SPEED_RPM_ABS_MAX;
        if (c.arg < -SPEED_RPM_ABS_MAX) c.arg = -SPEED_RPM_ABS_MAX;
        s_spd_target = (float)c.arg;          /* 负数 = 反转 */
        /* 回显：确认命令真的到了。
         * 2026-12-09 12:37 的 4.2 里 450 段一直停在 150rpm、duty 恒 0.047，
         * 但分不清是"命令没收到"还是"收到了没跟上去"。这一行把两者分开：
         * 有这行 = 命令到了；没有 = 命令在路上丢了（查 UART_RX_SIZE / 接线）。
         * 只有 20 来字符，1.7ms，不影响控制。 */
        printf("[速度] 目标 -> %ld rpm\r\n", (long)c.arg);

        if (g_mode != MODE_HALL) {
            motor_start(MODE_HALL);
        }
        /* 已在速度模式：只改目标，不重启（重启会重新标定 + 重走软起动）。
         * 目标符号变了，由 task_1ms 里的换向逻辑先降速再切方向。 */
        break;

    case CMD_POS:
        s_pos_target = c.arg;
        motor_start(MODE_POS);
        break;

    case CMD_REL:
        s_pos_target = Hall_GetCount()
                     + c.arg * (int32_t)(6u * MOTOR_POLE_PAIRS);
        motor_start(MODE_POS);
        break;

    case CMD_TORQUE: {
        float q = (float)c.arg / 1000.0f;      /* mA -> A */
        if (q >  TRQ_IMAX) q =  TRQ_IMAX;
        if (q < -TRQ_IMAX) q = -TRQ_IMAX;

        int8_t dir = (q >= 0.0f) ? 1 : -1;
        s_trq_target = fabsf(q);

        if (g_mode == MODE_TORQUE) {
            /* 已经在力矩模式：只改目标，不重新走 motor_start。
             * motor_start 里要重新标定零点（100ms），会把已经建起来的电流打断。 */
            if (dir != s_trq_dir) {
                s_trq_dir = dir;
                DRV_SetDirection(dir);
                s_trq_int = 0.0f;
            }
        } else {
            s_trq_dir = dir;
            motor_start(MODE_TORQUE);
        }
        break;
    }

    case CMD_DIAG: {
        float i[3];
        uint16_t cur[ADC_CUR_NUM], slow[ADC_SLOW_NUM];
        read_currents_now(&i[0], &i[1], &i[2]);
        ADC_GetRawCodes(cur, slow);
        printf("[诊断] 电流有效=%u  I=%d/%d/%d mA  峰值=%dmA\r\n",
               (unsigned)DRV_IsEnabled(),
               (int)(i[0] * 1000.0f), (int)(i[1] * 1000.0f), (int)(i[2] * 1000.0f),
               (int)(s_ipk * 1000.0f));
        printf("[诊断] 原始码 IA=%u IB=%u IC=%u VREF=%u | CBUS=%u VBUS=%u NTC=%u | step=%u\r\n",
               cur[ADC_CUR_IOUTA], cur[ADC_CUR_IOUTB], cur[ADC_CUR_IOUTC], cur[ADC_CUR_VREF],
               slow[ADC_SLOW_CBUS], slow[ADC_SLOW_VBUS], slow[ADC_SLOW_NTC],
               (unsigned)DRV_GetStep());
        break;
    }

    case CMD_EN_DIAG: {
        /* 只使能、不开栅极、不进任何模式。
         *
         * 为什么需要它：之前所有的 D 诊断都是在停机态发的，EN=0 时 DRV8353 在睡眠，
         * 电流放大器输出被拉低到 0V，原始码本来就接近 0 -- 那种数据不能用来判断零点。
         * 而一进正常模式就可能被保护误停机，于是"使能后模拟量到底长什么样"
         * 这块数据一直拿不到。这里把 EN 拉高、栅极保持全关（电机不会有任何电流），
         * 连打 20 组原始码，1 秒内就能定性。 */
        uint16_t cur[ADC_CUR_NUM], slow[ADC_SLOW_NUM];

        g_mode        = MODE_STOP;      /* 停机态：保护与电流环都不动作 */
        s_duty        = 0.0f;
        s_duty_target = 0.0f;
        s_ipk         = 0.0f;
        DRV_SetDuty(0.0f);
        DRV_Coast();
        TIME_DelayUs(20000);

        printf("[使能诊断] 开始：EN 拉高，栅极保持全关，电机不会有任何电流\r\n");
        printf("[使能诊断] 使能前 nFAULT=%s\r\n", DRV_IsFault() ? "低(故障)" : "高(正常)");
        DRV_Enable();

        for (uint8_t k = 0; k < 20u; k++) {
            HAL_Delay(50);
            ADC_GetRawCodes(cur, slow);
            printf("[使能诊断] t=%4ums nFAULT=%s EN=%u | IA=%4u IB=%4u IC=%4u VREF=%4u"
                   " | CBUS=%4u VBUS=%4u NTC=%4u\r\n",
                   (unsigned)(k * 50u + 50u),
                   DRV_IsFault() ? "低" : "高", (unsigned)DRV_IsEnabled(),
                   cur[ADC_CUR_IOUTA], cur[ADC_CUR_IOUTB], cur[ADC_CUR_IOUTC],
                   cur[ADC_CUR_VREF],
                   slow[ADC_SLOW_CBUS], slow[ADC_SLOW_VBUS], slow[ADC_SLOW_NTC]);
        }

        DRV_Disable();
        printf("[使能诊断] 结束，EN 已拉低。判读：\r\n");
        printf("           三相原始码应稳定在 VREF/2 ≈ 2048 附近，且三路彼此接近\r\n");
        printf("           仍接近 0   -> 放大器没工作 / 3.3V 参考没建立\r\n");
        printf("           乱跳       -> 输入悬空或接触不良\r\n");
        printf("           nFAULT=低  -> 驱动芯片在报故障，查相线短路/自举电容/供电\r\n");
        break;
    }

    case CMD_BUS_TRIM:
        /* O <mA>：对着外部电流表把母线零点调平。
         * 正数 = 从读数里减掉这么多 mA。
         * 例：电流表 60mA 而固件报 190mA -> 发 O130。 */
        ADC_SetBusTrim((float)c.arg / 1000.0f);
        printf("[母线零点] 扣掉 %ld mA，之后读数 = 原始读数 - %.3f A\r\n",
               (long)c.arg, (double)ADC_GetBusTrim());
        break;

    case CMD_SAMPLE_PT: {
        /* K <counts>：0 = 固定 35.1us（默认）；n = 动态，高边关断后 n 个计数
         * 1 计数 = 5.95ns，250 计数 = 1.5us。 */
        uint16_t g = (c.arg <= 0) ? 0u : (uint16_t)((c.arg > 4000) ? 4000 : c.arg);
        DRV_SetSampleGuard(g);
        if (g == 0u) {
            printf("[采样点] 固定模式 t=35.1us（ARR-%u）\r\n", (unsigned)DRV_SAMPLE_BACK);
        } else {
            printf("[采样点] 动态模式：高边关断 + %u 计数 = %.2f us；当前 duty=%.1f%% -> t=%.2f us\r\n",
                   (unsigned)g, (double)(g * 0.00595),
                   (double)(DRV_GetDuty() * 100.0f),
                   (double)(DRV_GetDuty() * 50.0f + g * 0.00595));
        }
        break;
    }

    case CMD_NOISE:
        /* 只置标志，采样在 1kHz 任务里做，不阻塞控制 */
        noise_probe_start();
        printf("[噪声] 开始采集 %u 拍（每 1ms 一拍，扣共模之前的原始码）\r\n",
               (unsigned)NOISE_N_DEFAULT);
        break;

    case CMD_HALL_DIAG: {
        /* 专门用来定位"电机在转但转速恒为 0"。
         *
         * Hall_GetSpeedRpm() 返回 0 只有三个互斥原因：
         *   gate_period: period_us < 150      -> 边沿太密（干扰）或从未算过周期
         *   gate_valid : valid == 0          -> 复位后还没确认到任何有效跳变
         *   gate_stall : 300ms 没有新边沿    -> 真的停转 / 霍尔没信号
         * 只打一行 rpm=0 分不清是哪一条，这里三条全部打出来，并给出判读建议。
         *
         * 注意 valid 的坑：motor_start() 里调了 Hall_Reset()，它把 valid 清 0；
         * 而 Hall_IsStalled() 里 `if (!valid) return 1`，于是"刚复位"会被
         * 当成"已停转"，转速恒 0。换相走的是 Hall_OnEdge(raw)，不依赖 valid，
         * 所以电机会照常转起来 -- 现象就是"在转但读不到速度"。 */
        hall_diag_t hd;
        hall_est_t  he;
        Hall_GetDiag(&hd);
        Hall_GetEst(&he);

        printf("[霍尔诊断] raw=%u%u%u live=%u%u%u step=%d dir=%+d count=%ld edges=%lu\r\n",
               (hd.raw >> 2) & 1u, (hd.raw >> 1) & 1u, hd.raw & 1u,
               (hd.live >> 2) & 1u, (hd.live >> 1) & 1u, hd.live & 1u,
               (int)hd.step, (int)hd.dir, (long)hd.count, (unsigned long)hd.edges);
        printf("[霍尔诊断] period_us=%lu  since_edge=%lums  valid=%u  stalled=%u\r\n",
               (unsigned long)hd.period_us, (unsigned long)hd.since_edge_ms,
               (unsigned)hd.valid, (unsigned)hd.stalled);
        printf("[霍尔诊断] cycle_us=%lu (6 边沿累加，已攒 %u/6)  -> 转速用它，不用 period_us\r\n",
               (unsigned long)hd.cycle_us, (unsigned)hd.cycle_fill);
        /* 六扇区宽度标定：w 归一化后和 = 6.0，1.00 = 等宽（未标定）。
         * 标定完成后 w 就是实测比例，Hall_GetEst 用它给每个扇区单独算宽度，
         * 消掉"按 60 度等宽插值"带来的 +-20 度系统误差。
         * 电机刚起转时"已攒 N/6 步"会慢慢涨，跑满 6 个电周期后到 6/6。 */
        printf("[霍尔诊断] 扇区=%s 已攒%u/6步 w=%.2f/%.2f/%.2f/%.2f/%.2f/%.2f (和应6.00)\r\n",
               hd.sector_cal ? "已标定" : "未标定", (unsigned)hd.sector_cnt,
               (double)hd.sector_w[0], (double)hd.sector_w[1], (double)hd.sector_w[2],
               (double)hd.sector_w[3], (double)hd.sector_w[4], (double)hd.sector_w[5]);
        printf("[霍尔诊断] 角度 elec=%.1f度 本扇区已走=%.1f度 valid=%u | 外推偏差 最近=%.1f度 最大=%.1f度\r\n",
               (double)he.elec_deg, (double)he.frac_deg, (unsigned)he.valid,
               (double)he.err_deg, (double)he.err_max_deg);
        printf("[霍尔诊断] 闸门: period<150=%u  valid==0=%u  300ms无边沿=%u  -> rpm=%.1f\r\n",
               (unsigned)hd.gate_period, (unsigned)hd.gate_valid,
               (unsigned)hd.gate_stall,
               Hall_GetSpeedRpm(MOTOR_POLE_PAIRS));
        printf("           判读：valid==0 且 edges 一直在涨 -> Hall_Reset 复位后\r\n");
        printf("                 尚未确认到有效跳变（设计缺陷，需修）\r\n");
        printf("                 period<150 -> 霍尔线受 PWM 干扰，边沿过密\r\n");
        printf("                 300ms无边沿 且 live 不变 -> 霍尔没信号/断线\r\n");
        printf("                 live 在变 但 edges 不涨 -> 确认计数被消隐/毛刺分支吃掉\r\n");
        break;
    }

    case CMD_KP:
        if (c.arg < 1)   c.arg = 1;
        if (c.arg > 500) c.arg = 500;
        s_trq_kp = (float)c.arg / 1000.0f;
        printf("[整定] Kp=%d/1000\r\n", (int)c.arg);
        break;

    case CMD_KI:
        if (c.arg < 1)    c.arg = 1;
        if (c.arg > 5000) c.arg = 5000;
        s_trq_ki = (float)c.arg / 1000000.0f;
        printf("[整定] Ki=%d/1000000\r\n", (int)c.arg);
        break;

    case CMD_INFO:
        PROTO_Info(FW_VER, (int32_t)(ADC_GetVdda() * 1000.0f), MOTOR_POLE_PAIRS);
        break;

    case CMD_ZERO:
        motor_stop("清零");
        Hall_ZeroCount();
        s_pos_target = 0;
        PROTO_Event(0, "zeroed");
        break;

    case CMD_RATE:
        if (c.arg < 1)  c.arg = 1;
        if (c.arg > 50) c.arg = 50;
        s_tele_hz = (uint16_t)c.arg;
        PROTO_Event(0, "rate ok");
        break;

    case CMD_QUERY:
        s_tele_next = HAL_GetTick();           /* 立刻发一帧 */
        break;

    case CMD_STOP:
        motor_stop("串口停机");
        break;

    default:
        PROTO_Event(2, "unknown cmd");
        break;
    }
}

/* 遥测：按 s_tele_hz 的频率发一帧，全部定点整数 */
static void task_telemetry(void)
{
    uint32_t now = HAL_GetTick();
    if ((int32_t)(now - s_tele_next) < 0) {
        return;
    }
    s_tele_next = now + 1000u / (s_tele_hz ? s_tele_hz : 10u);

    uint16_t fl = 0;
    if (DRV_IsFault())                    fl |= FLT_FAULT;
    if (s_smp.vbus < VBUS_MIN_V)          fl |= FLT_UNDERVOLT;
    if (s_smp.vbus > VBUS_MAX_V)          fl |= FLT_OVERVOLT;
    if (s_smp.ibus > IBUS_MAX_A)          fl |= FLT_OVERCUR;
    if (s_smp.temp_c > TEMP_MAX_C)        fl |= FLT_OVERTEMP;
    uint8_t hr = Hall_ReadRaw();
    if (hr == 0u || hr == 7u)             fl |= FLT_HALL_BAD;
    (void)s_flags;
    s_flags = fl;

    float ia, ib, ic;
    read_currents_now(&ia, &ib, &ic);

    /* 力估计用的 256 点（12.8ms）块平均，与上面 1.6ms 那份不是同一路。
     * 换相不清零、跨多个霍尔状态，所以它给的是"平均电流"，适合算力矩/抓持力。 */
    float ifa, ifb, ifc;
    ADC_GetPhaseCurrentsForce(&ifa, &ifb, &ifc);

    PROTO_Telemetry(now,
                    (uint8_t)g_mode,
                    Hall_GetCount(),
                    (int32_t)(Hall_GetSpeedRpm(MOTOR_POLE_PAIRS) * 10.0f),
                    (int32_t)(ia * 1000.0f),
                    (int32_t)(ib * 1000.0f),
                    (int32_t)(ic * 1000.0f),
                    (int32_t)(s_smp.ibus * 1000.0f),
                    (int32_t)(s_smp.vbus * 100.0f),
                    (int32_t)(s_smp.temp_c * 10.0f),
                    (uint16_t)(s_duty * 1000.0f),
                    fl,
                    hr,                      /* 用同一个 hr，别再读一次：*/
                    (int32_t)(ifa * 1000.0f),/* 两次读之间可能变，会出现  */
                    (int32_t)(ifb * 1000.0f),/* flags=0 而 hall 非法的自   */
                    (int32_t)(ifc * 1000.0f));/* 相矛盾帧（实测出现过）。  */
}

/* ==========================================================================
 *                              系统时钟
 * ========================================================================== */

static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState       = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM       = 8;
    RCC_OscInitStruct.PLL.PLLN       = 336;
    RCC_OscInitStruct.PLL.PLLP       = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ       = 4;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        /* HSE 起不来（晶振/负载电容/焊接问题）：不要死循环，
         * 退回内部 HSI 16MHz，至少让串口还能说话。
         * 16MHz/8*168/2 = 168MHz，VCO=336MHz 在允许范围内。 */
        s_clk_fallback = 1;

        RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
        RCC_OscInitStruct.HSIState       = RCC_HSI_ON;
        RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
        RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;
        RCC_OscInitStruct.PLL.PLLSource  = RCC_PLLSOURCE_HSI;
        RCC_OscInitStruct.PLL.PLLM       = 8;
        RCC_OscInitStruct.PLL.PLLN       = 168;
        RCC_OscInitStruct.PLL.PLLP       = RCC_PLLP_DIV2;
        RCC_OscInitStruct.PLL.PLLQ       = 7;
        if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
            Error_Handler();            /* 连 HSI 都起不来，只能红灯慢闪 */
        }
    }

    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                     | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK) {
        Error_Handler();
    }
}

void Error_Handler(void)
{
    /* 硬错误：红灯 2Hz 慢闪。串口不响的时候，红灯慢闪 = 初始化失败，
     * 红灯完全不亮也不闪 = 程序根本没跑（下载 / BOOT0 / 供电问题）。 */
    GPIO_InitTypeDef gpio = {0};

    __disable_irq();
    __HAL_RCC_GPIOF_CLK_ENABLE();
    HAL_GPIO_WritePin(LED_R_PORT, LED_R_PIN, GPIO_PIN_SET);
    gpio.Pin   = LED_R_PIN;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LED_R_PORT, &gpio);

    while (1) {
        for (volatile uint32_t i = 0; i < 400000u; i++) {
            __NOP();
        }
        HAL_GPIO_TogglePin(LED_R_PORT, LED_R_PIN);
    }
}
