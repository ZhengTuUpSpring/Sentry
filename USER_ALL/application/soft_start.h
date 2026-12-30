#ifndef SOFT_START_H
#define SOFT_START_H

/*
 * 底盘轮速软启动（限斜率缓启动）
 *
 * 使用说明:
 *  - 缓的是「麦轮解算后的每轮 RPM 目标」，不是电流指令。
 *    接入点在 Chassis_WheatWheel_Solution() 里 targetspeedM[A-D] 算出之后、PID 之前。
 *  - 4 轮各持独立状态, 状态内部自动回写, 调用方无需保存 cur。
 *  - SOFT_START_TIME_S = 0 即关闭缓启动（直通）。
 */

/* 软启动时间: 满量程(0 -> limit)走完所需的秒数。0 = 关闭缓启动 */
#define SOFT_START_TIME_S   0.4f

/* 满量程: 必须与喂入的轮速目标同量纲。当前喂入的是 RPM 量纲, 取 3000 */
#define SOFT_START_LIMIT_RPM 3000.0f

/*
 * 单轴限斜率软启动(核心函数)
 *   cur   : 上一拍实际输出(状态)
 *   des   : 本拍目标值
 *   limit : 该轴满量程
 *   dt    : 本拍真实时间(秒)
 *   T     : 软启动时间(满量程走完所需秒数), 0 = 关闭
 *   返回  : 本拍应下发的输出
 */
float soft_start_axis(float cur, float des, float limit, float dt, float T);

/*
 * 对 4 个轮速目标统一软启动。dt 传真实时间步长(秒)。
 * 4 轮独立状态, 内部回写, 直接修改传入的 4 个目标值。
 */
void soft_start_wheels(float *tgt0, float *tgt1, float *tgt2, float *tgt3, float dt);

/*
 * 调试快照: 每拍把轮 0 的「软启动前目标(des) / 软启动后输出(out) / 实际转速反馈(rpm)」
 * 写进一个全局结构, 供打印任务以 CSV 形式输出, 用于观察缓启动爬坡曲线。
 * 由 Chassis_WheatWheel_Solution 写入, 由 MotorDebug_PrintTask 读取。
 */
typedef struct {
    float des_rpm;   /* 软启动前的目标转速 (RPM) */
    float out_rpm;   /* 软启动后的输出转速 (RPM) */
    float fb_rpm;    /* 电机实际转速反馈 (RPM) */
} SoftStartDebug_t;

extern SoftStartDebug_t soft_start_debug;

#endif /* SOFT_START_H */
