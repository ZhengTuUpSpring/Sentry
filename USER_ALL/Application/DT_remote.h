#ifndef __UART_BSP_H__
#define __UART_BSP_H__

#include "main.h"

#define BUFF_SIZE              18U
#define DBUS_OFFLINE_TIMEOUT    50U
#define DBUS_CHANNEL_OFFSET   1024
#define DBUS_CHANNEL_LIMIT     700

extern uint8_t rx_buff[BUFF_SIZE];

typedef struct
{
    uint8_t online;

    struct
    {
        int16_t ch[5]; /* 0~3为摇杆，4为拨轮，已经减去1024 */
        uint8_t s1;    /* 左侧拨杆：1、2、3 */
        uint8_t s2;    /* 右侧拨杆：1、2、3 */
    } rc;

    struct
    {
        int16_t x;
        int16_t y;
        int16_t z;
        uint8_t press_l;
        uint8_t press_r;
    } mouse;

    uint16_t key;
} remoter_t;

extern volatile remoter_t remoter;

/* 下面这些量可以直接加入Keil Watch窗口。 */
extern volatile uint32_t dbus_rx_count;
extern volatile uint32_t dbus_error_count;
extern volatile uint16_t dbus_last_size;
extern volatile uint32_t dbus_last_uart_error;
extern volatile uint32_t dbus_last_update_tick;

void DBUS_Init(void);
uint8_t DBUS_Parse(remoter_t *remote, const uint8_t *buf);
uint8_t DBUS_IsOnline(void);

/* 上板遥控器原始通道 → 下板底盘（0x300，FDCAN） */
void RC_CAN_send_to_baseboard_chassis(int16_t RC_ch0, int16_t RC_ch1, int16_t RC_roll, int16_t RC_ch2, int16_t RC_s1, int16_t RC_s2);

/* 通用摇杆死区：|value| < deadzone 归零，否则原样返回（不做减偏置） */
int16_t apply_deadzone(int16_t value, int16_t deadzone);

/* 摇杆死区：DBUS 中位抖动一般 ±5~10 刻度，先给 10，实测再收窄 */
#define RC_ANGLE_DEADBAND       10
/* 满杆角速度（deg/s）：摇杆打满时 yaw/pitch 转多快，按手感调 */
#define RC_YAW_MAX_SPEED_DEG    50.0f
#define RC_PITCH_MAX_SPEED_DEG  40.0f
/* 摇杆满量程（与 rc_unified 的 RC_UNIFIED_CH_RANGE 对齐） */
#define RC_ANGLE_CH_RANGE       660.0f

/* 积分器状态，一个轴一个实例 */
typedef struct
{
    float angle;      /* 当前累计目标角（deg） */
    float max_speed;  /* 摇杆满量程对应的角速度（deg/s） */
    float min_angle;  /* 目标角下限（deg） */
    float max_angle;  /* 目标角上限（deg） */
    int16_t deadband; /* 摇杆死区（通道刻度，绝对值） */
} rc_angle_integrator_t;

extern float RC_AngleIntegrate(rc_angle_integrator_t *it, int16_t ch, float dt);
#endif /*__UART_BSP_H__ */
