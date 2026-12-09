/**
  ******************************************************************************
  * @file    bsp_proto.c
  * @brief   上位机通信协议实现
  ******************************************************************************
  */

#include "main.h"
#include "bsp_proto.h"
#include "bsp_uart.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ---------------- 命令解析 ---------------- */

proto_cmd_t PROTO_Poll(void)
{
    char line[24];
    proto_cmd_t c = { CMD_NONE, 0 };

    if (!UART_ReadLine(line, sizeof(line))) {
        return c;
    }

    /* 去掉前导空格 */
    char *p = line;
    while (*p == ' ' || *p == '\t') {
        p++;
    }

    int32_t v = (int32_t)atol(p + 1);   /* 单字母命令，参数从第 2 个字符开始 */

    switch (p[0]) {
    /* 沿用之前手动验证过的字母，避免换协议后老习惯失效 */
    case 'P': case 'p': c.id = CMD_POS;    c.arg = v; break;
    case 'R': case 'r': c.id = CMD_REL;    c.arg = v; break;
    case 'V': case 'v': c.id = CMD_SPEED;  c.arg = v; break;
    case 'Q': case 'q': c.id = CMD_TORQUE; c.arg = v; break;
    case 'S': case 's': c.id = CMD_STOP;   c.arg = 0; break;
    case 'Z': case 'z': c.id = CMD_ZERO;   c.arg = 0; break;
    case 'F': case 'f': c.id = CMD_RATE;   c.arg = v; break;
    case 'M': case 'm': c.id = CMD_MODE;   c.arg = v; break;
    case 'A': case 'a': c.id = CMD_KP;     c.arg = v; break;
    case 'B': case 'b': c.id = CMD_KI;     c.arg = v; break;
    case 'D': case 'd': c.id = CMD_DIAG;   c.arg = 0; break;
    case 'I': case 'i': c.id = CMD_INFO;   c.arg = 0; break;
    case 'E': case 'e': c.id = CMD_EN_DIAG; c.arg = 0; break;
    case 'H': case 'h': c.id = CMD_HALL_DIAG; c.arg = 0; break;
    case 'N': case 'n': c.id = CMD_NOISE;     c.arg = 0; break;
    case 'K': case 'k': c.id = CMD_SAMPLE_PT; c.arg = v; break;
    case 'O': case 'o': c.id = CMD_BUS_TRIM; c.arg = v; break;
    case '?':           c.id = CMD_QUERY;  c.arg = 0; break;
    default:            c.id = CMD_BAD;    c.arg = 0; break;
    }
    return c;
}

/* ---------------- 发送 ---------------- */

void PROTO_Init(void)
{
    /* 目前无需额外初始化，串口由 bsp_uart 负责 */
}

void PROTO_Telemetry(uint32_t ms, uint8_t mode, int32_t pos, int32_t rpm10,
                     int32_t ia, int32_t ib, int32_t ic, int32_t ibus,
                     int32_t vbus, int32_t temp10, uint16_t duty,
                     uint16_t flags, uint8_t hall,
                     int32_t ifa, int32_t ifb, int32_t ifc)
{
    char buf[176];
    int n = snprintf(buf, sizeof(buf),
                     "$T,%lu,%u,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%u,%u,%u,%ld,%ld,%ld\n",
                     (unsigned long)ms, (unsigned)mode,
                     (long)pos, (long)rpm10,
                     (long)ia, (long)ib, (long)ic,
                     (long)ibus, (long)vbus, (long)temp10,
                     (unsigned)duty, (unsigned)flags, (unsigned)hall,
                     (long)ifa, (long)ifb, (long)ifc);
    if (n > 0) {
        UART_SendString(buf);
    }
}

void PROTO_Info(const char *ver, int32_t vdda_mv, uint8_t pole_pairs)
{
    char buf[96];
    int n = snprintf(buf, sizeof(buf), "$I,%s,%ld,%u,%s,%s\n",
                     ver, (long)vdda_mv, (unsigned)pole_pairs, __DATE__, __TIME__);
    if (n > 0) {
        UART_SendString(buf);
    }
}

void PROTO_Event(uint16_t code, const char *msg)
{
    char buf[96];
    int n = snprintf(buf, sizeof(buf), "$E,%u,%s\n", (unsigned)code, msg);
    if (n > 0) {
        UART_SendString(buf);
    }
}
