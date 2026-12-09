/**
  ******************************************************************************
  * @file    bsp_proto.h
  * @brief   上位机通信协议（文本行，跨 Windows / Ubuntu）
  *
  * 设计原则：
  *   1) 人可读、串口助手能直接调，便于现场排查
  *   2) 遥测帧全部用定点整数，避免 MicroLIB 的浮点 printf（一行要 10ms）
  *   3) 一帧一行，'$' 开头，'\n' 结尾，上位机按行切分
  ******************************************************************************
  */

#ifndef __BSP_PROTO_H
#define __BSP_PROTO_H

#include "bsp_pinmap.h"

/* 模式号，和上位机、main.c 的 mode_e 必须一致 */
#define PROTO_MODE_STOP      0
#define PROTO_MODE_OPEN      1
#define PROTO_MODE_SPEED     2
#define PROTO_MODE_POS       3
#define PROTO_MODE_TORQUE    4

/* 命令字 */
typedef enum {
    CMD_NONE = 0,
    CMD_MODE,       /* M <0~4>   切换模式 */
    CMD_SPEED,      /* S <rpm>   速度目标（进入速度模式） */
    CMD_POS,        /* P <count> 绝对位置（进入位置模式） */
    CMD_REL,        /* R <revs>  相对圈数（进入位置模式） */
    CMD_TORQUE,     /* Q <mA>    力矩目标相电流（进入力矩模式） */
    CMD_ZERO,       /* Z         位置清零 */
    CMD_RATE,       /* F <hz>    遥测频率 1~50 */
    CMD_QUERY,      /* ?         立即回一帧状态 */
    CMD_STOP,       /* X         停机 */
    CMD_DIAG,       /* D         打印一次瞬时采样（诊断采样链路） */
    CMD_INFO,       /* I         固件信息（版本 / VDDA / 极对数 / 编译时间） */
    CMD_EN_DIAG,    /* E         只使能不开栅极，连打原始码（诊断模拟量链路） */
    CMD_HALL_DIAG,  /* H         打印霍尔/测速内部状态（诊断转速恒 0） */
    CMD_NOISE,      /* N         相电流噪声探针：σ/峰峰/通道相关系数（不阻塞） */
    CMD_SAMPLE_PT,  /* K <counts> 采样时刻：0=固定 35.1us，n=高边关断后 n 计数 */
    CMD_BUS_TRIM,   /* O <mA>     母线电流零点微调：从读数里减掉这么多 mA */
    CMD_KP,         /* A <kp*1000> 电流环 Kp 在线整定 */
    CMD_KI,         /* B <ki*1e6>  电流环 Ki 在线整定 */
    CMD_BAD
} cmd_id_t;

typedef struct {
    cmd_id_t id;
    int32_t  arg;
} proto_cmd_t;

/* 故障位（遥测帧最后一位） */
#define FLT_FAULT       0x0001u   /* DRV8353 nFAULT 拉低 */
#define FLT_UNDERVOLT   0x0002u
#define FLT_OVERVOLT    0x0004u
#define FLT_OVERCUR     0x0008u
#define FLT_OVERTEMP    0x0010u
#define FLT_STALL       0x0020u   /* 位置无进展 */
#define FLT_HALL_BAD    0x0040u   /* 霍尔状态非法 */

void        PROTO_Init(void);

/* 取一条命令，没有则返回 CMD_NONE */
proto_cmd_t PROTO_Poll(void);

/* 发一帧遥测。全部整数：
 *   ms      上电毫秒
 *   mode    模式号
 *   pos     位置计数
 *   rpm10   转速 x10
 *   ia/ib/ic 相电流 mA（瞬时值）
 *   ibus    母线电流 mA
 *   vbus    母线电压 10mV
 *   temp10  温度 x10
 *   duty    占空比 x1000
 *   flags   故障位
 *   hall    霍尔原始 3bit（(HA<<2)|(HB<<1)|HC），上位机靠它判霍尔是否正常 */
void        PROTO_Telemetry(uint32_t ms, uint8_t mode, int32_t pos, int32_t rpm10,
                            int32_t ia, int32_t ib, int32_t ic, int32_t ibus,
                            int32_t vbus, int32_t temp10, uint16_t duty,
                            uint16_t flags, uint8_t hall,
                            int32_t ifa, int32_t ifb, int32_t ifc);

/* 固件信息帧：$I,<版本>,<VDDA mV>,<极对数>,<编译日期>,<编译时间> */
void        PROTO_Info(const char *ver, int32_t vdda_mv, uint8_t pole_pairs);

/* 事件/应答行：$E,<code>,<文字> */
void        PROTO_Event(uint16_t code, const char *msg);

#endif /* __BSP_PROTO_H */
