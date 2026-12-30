#ifndef __RC_DBUS_H
#define __RC_DBUS_H

#include "main.h"
#include "usart.h"

/**
 * DBUS(DR16) 帧格式：固定 18 字节，100kbps 8N1，帧率约 71Hz（14ms）
 *   ch0~ch3 / roll 各 11bit，中值 1024，解完范围 -660 ~ +660
 *   sw1/sw2 在 byte5 的 bit4~7
 *
 * 接收方式：USART3 逐字节中断（RXNE）+ 空闲中断（IDLE）。
 *   DBUS 只有约 1278 字节/秒，逐字节中断开销可忽略，
 *   收满 18 字节立刻解析，IDLE 只用于帧重同步。
 */

/* 一帧的字节数 */
#define DBUS_FRAME_LEN      (18)

#define DBUS_HUART          huart3

typedef struct
{
    int16_t ch0;
    int16_t ch1;
    int16_t ch2;
    int16_t ch3;
    int16_t roll;
    uint8_t sw1;
    uint8_t sw2;
} rc_info_t;

extern rc_info_t rc_dbus;
extern uint8_t   dbus_buf[DBUS_FRAME_LEN];

/* 接收状态：frame_ok 持续增长说明遥控在线，可用作断线判断依据 */
typedef struct
{
    volatile uint32_t frame_ok;    /* 成功解析的帧数 */
    volatile uint32_t frame_err;   /* 长度不对、被丢弃的帧数 */
} dbus_diag_t;

extern dbus_diag_t dbus_diag;

void dbus_init(void);
void dbus_uart_irq_handler(UART_HandleTypeDef *huart);

#endif
