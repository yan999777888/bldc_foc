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
#define FW_VER                  "1.5"

/* ★电机极对数：断电手转一圈，数霍尔完整循环几次（100->110->...->101->100）。
 * Z5BLD500-48GU-30S 实测：手转一圈 E=24 个边沿 -> 24/6 = 4 极对（8 极）。 */
#define MOTOR_POLE_PAIRS        4u

/* 欠压阈值：台架现在用 12.6V 电池（3S），先按 10V 设；
 * 换 6S/24V 电池组时改回 18.0f，否则 12.6V 电池会被判欠压、拒绝启动。 */
#define VBUS_MIN_V              10.0f
#define VBUS_MAX_V              30.0f   /* 过压保护（板子能到 60V，按电池组设） */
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
#define SPEED_KP                0.0008f /* 每 rpm 误差给多少占空比 */
#define SPEED_KI                0.00003f/* 积分，1kHz 调用 */
#define SPEED_DUTY_MAX          0.35f   /* 占空比上限，防止堵转时硬顶 */
#define SPEED_REV_RPM           60.0f   /* 低于这个转速才允许换向 */
#define SPEED_RPM_ABS_MAX       3000    /* 目标转速绝对值上限（铭牌值） */

/* 位置环（级联）。单位：count = 一个霍尔边沿 = 1/(6*极对数) 圈机械角。
 * 4 极对 -> 一圈 24 个 count；30:1 减速箱 -> 输出轴一圈 720 个 count。 */
#define POS_KP                  10.0f   /* 每个 count 误差给多少 rpm */
#define POS_VMAX                700.0f  /* 位置移动时的最高转速 */
#define POS_KP_V                0.0008f /* 速度环 P */
#define POS_KI_V                0.000015f/* 速度环 I（1kHz） */
#define POS_DUTY_MAX            0.50f   /* 位置模式占空比上限 */
#define POS_DEADBAND            2       /* 到位判定：±2 count = ±30 度电角度（1 count = 15 度机械角） */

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
static uint32_t  s_spd_rev_ms   = 0;      /* 换向等待计时起点，超时保护用 */
static int32_t   s_pos_target   = 0;    /* 位置模式目标 count */
static float     s_pos_int      = 0.0f; /* 位置环速度积分 */
static int8_t    s_pos_dir      = 1;    /* 位置模式当前方向 */
static int32_t   s_pos_best     = 0x7FFFFFFF; /* 位置模式见过的最小误差 */
static uint32_t  s_pos_ok_ms    = 0;    /* 上次刷新最小误差的时刻 */
static uint8_t   s_pos_braking  = 0;    /* 1 = 到位刹车中，暂停换相 */
static float     s_trq_target   = 0.0f; /* 力矩模式目标相电流 A */
static float     s_trq_int      = 0.0f; /* 力矩环积分 */
static int8_t    s_trq_dir      = 1;    /* 力矩模式方向 */
/* 电流环增益做成变量，串口 A/B 可以在线整定，不用每次改代码重编译 */
static float     s_trq_kp       = TRQ_KP;
static float     s_trq_ki       = TRQ_KI;
static volatile uint8_t s_oc_fast = 0;  /* 中断里发现瞬时过流，等主循环处理 */
static volatile float   s_ipk     = 0.0f;  /* 相电流峰值保持（约 50ms 衰减） */
static volatile float   s_i_pub[3];     /* 中断发布的滤波后三相电流，主循环读这个 */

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
static void task_report(void);
static void task_position(void);
static void task_cmd(void);
static void task_telemetry(void);

/* ==========================================================================
 *                                  主函数
 * ========================================================================== */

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
    } else if (aperr > POS_DEADBAND && (uint32_t)(now - s_pos_ok_ms) > 3000u) {
        motor_stop("位置无进展(方向反/堵转)");
        return;
    }

    /* 到位：误差进死区 -> 先刹车再断电。
     * 只靠滑行的话每次停的位置都不一样（惯量小也会漂），
     * 短接绕组能把转速迅速压到 0，重复性明显好。 */
    if (aperr <= POS_DEADBAND) {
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
        float rpm = Hall_GetSpeedRpm(MOTOR_POLE_PAIRS);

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
            s_spd_int = 0.0f;
            s_duty    = 0.0f;
            DRV_SetDirection(want);
            DRV_SetDuty(0.0f);
            DRV_ApplyHall(Hall_ReadRaw());
            return;
        }
        s_spd_rev_ms = HAL_GetTick();       /* 方向一致，计时清零 */

        float err = fabsf(s_spd_target) - rpm;

        s_spd_int += SPEED_KI * err;
        if (s_spd_int < 0.0f)          s_spd_int = 0.0f;
        if (s_spd_int > SPEED_DUTY_MAX) s_spd_int = SPEED_DUTY_MAX;

        float d = s_spd_int + SPEED_KP * err;
        if (d < 0.0f)           d = 0.0f;
        if (d > SPEED_DUTY_MAX) d = SPEED_DUTY_MAX;

        /* 限速：允许每毫秒最多涨 0.002（0->30% 约 150ms），
         * 否则一起步 PI 就直接给 20%+，电流冲击很大 */
        if (d > s_duty + 0.002f) d = s_duty + 0.002f;
        if (d < s_duty - 0.004f) d = s_duty - 0.004f;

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

/* 取一次瞬时相电流；驱动器没使能时返回全 0。
 * 数据来自中断发布的快照，主循环不直接读 ADC 缓冲，避免抢同一份缓存。 */
static void read_currents_now(float *ia, float *ib, float *ic)
{
    if (!DRV_IsEnabled()) {
        *ia = *ib = *ic = 0.0f;
        return;
    }
    *ia = s_i_pub[0];
    *ib = s_i_pub[1];
    *ic = s_i_pub[2];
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
        Hall_GetDiag(&hd);

        printf("[霍尔诊断] raw=%u%u%u live=%u%u%u step=%d dir=%+d count=%ld edges=%lu\r\n",
               (hd.raw >> 2) & 1u, (hd.raw >> 1) & 1u, hd.raw & 1u,
               (hd.live >> 2) & 1u, (hd.live >> 1) & 1u, hd.live & 1u,
               (int)hd.step, (int)hd.dir, (long)hd.count, (unsigned long)hd.edges);
        printf("[霍尔诊断] period_us=%lu  since_edge=%lums  valid=%u  stalled=%u\r\n",
               (unsigned long)hd.period_us, (unsigned long)hd.since_edge_ms,
               (unsigned)hd.valid, (unsigned)hd.stalled);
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
                    Hall_ReadRaw());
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
