#ifndef RC_UNIFIED_H
#define RC_UNIFIED_H

/**
 * @file  rc_unified.h
 * @brief 遥控器统一仲裁层（DT7 / VTM03 二选一）
 *
 * 背景：本工程 DT7（UART5 / DBUS，DT_remote.c）与 VTM03（UART7）两套遥控器
 *       都可能拿到有效数据。若两套同时往 0x300 发，谁抢到邮箱谁生效，底盘
 *       指令会在两源之间毫秒级交替覆盖。
 *
 * 本层做三件事：
 *   1) 两套遥控器各写各的槽（单写者，无锁）
 *   2) 按「当前源优先 + 超时切源」选出唯一生效源
 *   3) 把归一化结果写回 remoter，让 gimbal_task / shoot_task /
 *      send2down_board_task 等所有消费者零改动
 *
 * 归一化语义（与 DT_remote.h 的 remoter 完全对齐）：
 *   - 摇杆 ch0~ch3：-660 ~ +660，中位 0
 *   - s1 / s2：1 / 2 / 3（DT7 语义）
 *   - 拨轮 / mouse / key：按 remoter 原字段搬运
 */

#include "main.h"

/* ── 参数 ─────────────────────────────────────────────────────────── */

/** 源超时：超过该时间没收到有效帧，判定该源离线 */
#define RC_UNIFIED_TIMEOUT_MS    100U

/** 仲裁周期 */
#define RC_UNIFIED_PERIOD_MS     10U

/** 摇杆满量程 */
#define RC_UNIFIED_CH_RANGE      660

/* ── 类型 ─────────────────────────────────────────────────────────── */

typedef enum
{
    RC_SOURCE_NONE  = 0,
    RC_SOURCE_DT7   = 1,
    RC_SOURCE_VTM03 = 2,
} rc_source_e;

/** 归一化后的遥控帧（与 remoter 语义一致） */
typedef struct
{
    int16_t ch0;
    int16_t ch1;
    int16_t ch2;
    int16_t ch3;
    int16_t roller;

    uint8_t s1;
    uint8_t s2;

    int16_t mouse_x;
    int16_t mouse_y;
    int16_t mouse_z;
    uint8_t mouse_l;
    uint8_t mouse_r;
} rc_raw_t;

/* ── 接口 ─────────────────────────────────────────────────────────── */

/** DT7 帧入口（在 DBUS 解析完成后调用，任务上下文） */
void RC_Unified_FeedDt7(const rc_raw_t *raw);

/** VTM03 帧入口（在 VTM 任务解析完成后调用，任务上下文） */
void RC_Unified_FeedVtm(const rc_raw_t *raw);

/**
 * @brief 仲裁一拍，周期调用（RC_UNIFIED_PERIOD_MS）
 * @note  会把归一化结果写回 remoter；离线时写回中位值
 */
void RC_Unified_Arbitrate(void);

/** 当前生效源是否在线 */
uint8_t RC_Unified_IsOnline(void);

/** 当前生效源 */
rc_source_e RC_Unified_Source(void);

/** VTM03 挡位 + 按键 → (s1, s2) 映射，返回 0 表示无效帧应丢弃 */
uint8_t RC_VtmSwMap(uint8_t vtm_s1, uint8_t keys_s2,
                    uint8_t *out_s1, uint8_t *out_s2);

#endif /* RC_UNIFIED_H */
