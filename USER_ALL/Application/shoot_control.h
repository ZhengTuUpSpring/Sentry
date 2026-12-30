#ifndef __SHOT_CON_H
#define __SHOT_CON_H

#include "main.h"
#include <stdint.h>

/*==================================================================
 *  shoot_control.h  —  发射机构控制 (M3508 摩擦轮 x2 + M2006 拨弹)
 *
 *  对外接口分三层：
 *    1) 统一入口   Shoot_Request()  — 上层(遥控/决策)唯一需要调的函数
 *    2) 状态机层   Shoot_GetFireState / Shoot_ResetFireState / Shoot_SetFireStopMode
 *    3) 执行/底层   Shoot_TriggerAndFrictionWheelControl / Trigger_AntiBlockControl
 *
 *  依赖的全局句柄 (由 driver 层提供，不在此重复 extern)：
 *    friction_left / friction_right  —— drive_3508.h
 *    trigger_date                    —— drive_2006.h
 *    send_to_shootmotor()            —— can_config.h
 *==================================================================*/

/*==================== 发射状态机 ====================*/

/**
  * @brief 发射状态机状态
  * @note  流转: IDLE -> SPINUP -> READY -> SHOOT -> STOPPING -> (IDLE/SPINUP/READY)
  */
typedef enum
{
    FIRE_IDLE = 0,      /* 空闲：摩擦轮停转，等待启动请求 */
    FIRE_SPINUP,        /* 摩擦轮加速中：等待两轮转速达标 */
    FIRE_READY,         /* 就绪待发：摩擦轮已到位，等待拨弹指令 */
    FIRE_SHOOT,         /* 射击中：摩擦轮 + 拨弹同时输出 */
    FIRE_STOPPING       /* 停火中：拨弹立即停，摩擦轮可选延时关闭 */
} Shoot_FireState_e;

/*==================== 拨弹防堵转状态机 ====================*/

/**
  * @brief 拨弹防堵转状态
  * @note  MONITOR 判定堵转 -> REVERSE 反转排堵 -> RELEASE 释放 -> MONITOR
  *        反转重试超限 -> STOP（需 target_rpm=0 或超时自动恢复才能退出）
  */
typedef enum
{
    TRIGGER_ANTIBLOCK_IDLE = 0,    /* 空闲：等待首个非零目标 */
    TRIGGER_ANTIBLOCK_MONITOR,     /* 监控中：检测转速+电流 */
    TRIGGER_ANTIBLOCK_REVERSE,     /* 反转中：反向旋转排堵 */
    TRIGGER_ANTIBLOCK_RELEASE,     /* 释放中：短时停转等待 */
    TRIGGER_ANTIBLOCK_HOLD,        /* 暂停中：本轮重试耗尽后的等待期（保留，当前未使用） */
    TRIGGER_ANTIBLOCK_STOP         /* 永久停转：累计循环超限，需 target_rpm=0 复位 */
} TriggerAntiBlockState_e;

/*==================== 发射状态机参数 ====================*/

/* ---------- 摩擦轮就绪检测阈值 ---------- */
#define FIRE_FRICTION_READY_MIN_RPM        2000    /* 摩擦轮就绪最低转速 (单轮, RPM) */
#define FIRE_FRICTION_READY_MARGIN_RPM     300     /* 两摩擦轮最大允许速度差 (RPM) */
#define FIRE_STOPPING_DELAY_MS             120     /* 停火后摩擦轮延时关闭 (ms) */

/* ---------- 摩擦轮同步限幅 ---------- */
#define FRICTION_SYNC_MAX_DIFF_RPM         100     /* 两摩擦轮允许的最大转速差 (RPM) */

/* 摩擦轮反馈一阶低通滤波系数 (α 越小越平滑但响应越慢) */
#define SHOOT_SPEED_LPF_ALPHA              0.1f

/*==================== 拨弹防堵转参数 ====================*/

/* ---------- 触发/门限 ---------- */
#define TRIGGER_ANTIBLOCK_MIN_SET_RPM            1200    /* 低于此目标转速不启用堵转检测 */
#define TRIGGER_ANTIBLOCK_MAX_STALL_RPM          300     /* 堵转判定：实际转速上限 (绝对值) */
#define TRIGGER_ANTIBLOCK_MIN_CMD_CURRENT        2000    /* 堵转判定：上一帧下发电流下限 */
#define TRIGGER_ANTIBLOCK_ERR_RATIO              0.85f   /* 堵转判定：允许转速掉队比例
                                                            判定式: |speed| <= |target|*(1-ratio) */
#define TRIGGER_ANTIBLOCK_CONFIRM_MS             150     /* 堵转确认持续时间 (ms) */
#define TRIGGER_ANTIBLOCK_STARTUP_GUARD_MS       200     /* 目标由 0 变非 0 后的启动宽限期 (ms) */

/* ---------- 反转排堵 ---------- */
#define TRIGGER_ANTIBLOCK_REVERSE_RPM            2500    /* 反转目标转速 (转子端 RPM) */
#define TRIGGER_ANTIBLOCK_REVERSE_OUT_DEG        15.0f   /* 需要退出拨盘的【输出轴】角度 (deg) */
#define TRIGGER_ANTIBLOCK_REVERSE_MIN_MS         150     /* 反转最短时间，防编码器抖动误判到位 */
#define TRIGGER_ANTIBLOCK_REVERSE_TIMEOUT_MS     600     /* 反转超时兜底 (ms) */
#define TRIGGER_ANTIBLOCK_REDUCTION_RATIO        36.0f   /* M2006 P36 减速比 */
#define TRIGGER_ANTIBLOCK_MAX_RETRY              3       /* 反转总尝试次数，用完仍堵 -> STOP */
#define TRIGGER_ANTIBLOCK_RELEASE_MS             60      /* 反转后释放等待时间 (ms) */

/* ---------- 停火/复位 ---------- */
#define TRIGGER_ANTIBLOCK_CALL_GAP_RESET_MS      500     /* 多久没被调用即判定停火 (ms) */
#define TRIGGER_ANTIBLOCK_STOP_AUTO_RECOVER_MS   2000    /* STOP 多久后自动重试 (ms) */
#define TRIGGER_ANTIBLOCK_AUTO_RECOVER_MAX       2       /* 单次停火内最多自动恢复次数 */

/* 反转排堵的角度阈值，换算成转子 tick (8192 tick/圈)：
     输出轴角度 × 36 ÷ 360 × 8192
     15° -> 12288 tick */
#define TRIGGER_ANTIBLOCK_REVERSE_TICK                                  \
    ((int32_t)(TRIGGER_ANTIBLOCK_REVERSE_OUT_DEG *                      \
               TRIGGER_ANTIBLOCK_REDUCTION_RATIO / 360.0f * 8192.0f))

/*==================== 对外接口 ====================*/

/*--- 第一层：统一入口 (上层只需要这一个) ---*/

/**
  * @brief  射击统一入口 — 状态机裁决 + 防堵转过滤 + PID + CAN 下发
  * @param  friction_rpm  摩擦轮目标转速 (>0正转 <0反转 0=停)
  * @param  trigger_rpm   拨弹目标转速 (0=停)
  * @note   建议以固定周期调用 (如 1ms)；超时未调用会被防堵转模块判定为停火
  */
extern void Shoot_Request(int16_t friction_rpm, int16_t trigger_rpm);

/*--- 第二层：状态机 ---*/

/**
  * @brief  获取当前发射状态
  * @retval 当前 Shoot_FireState_e
  */
extern Shoot_FireState_e Shoot_GetFireState(void);

/**
  * @brief  重置发射状态机 — 回到 IDLE 并清零内部记忆
  * @note   紧急停火 / 异常恢复时调用
  */
extern void Shoot_ResetFireState(void);

/**
  * @brief  设置停火方式并强制进入 STOPPING
  * @param  immediate_stop  0 = 延时停火 (摩擦轮继续转 FIRE_STOPPING_DELAY_MS)
  *                         非0 = 立即停火 (立刻清空所有输出)
  */
extern void Shoot_SetFireStopMode(uint8_t immediate_stop);

/*--- 第三层：执行 / 底层 (一般由 Shoot_Request 内部调用，调试可单独用) ---*/

/**
  * @brief  摩擦轮 + 拨弹统一执行 — 防堵转过滤 + 低通滤波 + PID + CAN 下发
  * @param  friction_rpm  摩擦轮转速 (右轮内部自动取反)
  * @param  trigger_rpm   拨弹转速
  * @note   不含状态机裁决，直接下发
  */
extern void Shoot_TriggerAndFrictionWheelControl(int16_t friction_rpm, int16_t trigger_rpm);

/**
  * @brief  拨弹防堵转过滤 — 根据堵转状态篡改实际下发转速
  * @param  target_rpm  期望拨弹转速
  * @retval 实际应当下发的转速 (正常=原值；反转=反向转速；停转=0)
  * @note   target_rpm=0 会同时复位内部所有状态
  */
extern int16_t Trigger_AntiBlockControl(int16_t target_rpm);

/**
  * @brief  反转排堵是否进行中 — 供摩擦轮联动 (反转时摩擦轮需停转防卡弹)
  * @retval 1 = 正在反转排堵   0 = 其他
  */
extern uint8_t Trigger_AntiBlockIsReversing(void);

/*--- 遗留接口：实现在 drive_2006.c，仅控制拨弹 (无状态机/无摩擦轮) ---*/
extern void Shoot_TriggerWheelControl(int16_t trigger_rpm);

#endif /* __SHOT_CON_H */
