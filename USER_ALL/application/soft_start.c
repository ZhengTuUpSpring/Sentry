#include "soft_start.h"
#include "math.h"

/* 4 个轮各自独立的状态，跨调用保持 */
static float s_ss_state[4] = {0.0f, 0.0f, 0.0f, 0.0f};

/* 调试快照: 轮 0 的 目标/输出/反馈, 供打印任务观察缓启动效果 */
SoftStartDebug_t soft_start_debug = {0.0f, 0.0f, 0.0f};

/**
 * @brief 单轴限斜率软启动。
 *        用 tanh 把阶跃目标抹成 S 形爬坡：差值大时按 max_step 钳位，
 *        差值小时精确收敛到 des，无残余误差、终点不抖。
 */
float soft_start_axis(float cur, float des, float limit, float dt, float T)
{
    if (T <= 0.0f) return des;                 /* T=0 关闭缓启动, 直通 */
    const float max_step = fabsf(limit) * dt / T;   /* 每拍最大步长 */
    if (max_step <= 1e-9f) return des;         /* 防止分母为 0 */
    return cur + max_step * tanhf((des - cur) / max_step);
}

/**
 * @brief 对 4 个轮速目标统一做软启动。
 *        4 轮各持独立状态, 避免共用 cur 导致四轮互相污染;
 *        内部回写状态, 调用方无需关心。
 */
void soft_start_wheels(float *tgt0, float *tgt1, float *tgt2, float *tgt3, float dt)
{
    /* 记录软启动前的目标(des), 供调试观察爬坡 */
    soft_start_debug.des_rpm = *tgt0;

    s_ss_state[0] = soft_start_axis(s_ss_state[0], *tgt0, SOFT_START_LIMIT_RPM, dt, SOFT_START_TIME_S);
    s_ss_state[1] = soft_start_axis(s_ss_state[1], *tgt1, SOFT_START_LIMIT_RPM, dt, SOFT_START_TIME_S);
    s_ss_state[2] = soft_start_axis(s_ss_state[2], *tgt2, SOFT_START_LIMIT_RPM, dt, SOFT_START_TIME_S);
    s_ss_state[3] = soft_start_axis(s_ss_state[3], *tgt3, SOFT_START_LIMIT_RPM, dt, SOFT_START_TIME_S);

    *tgt0 = s_ss_state[0];
    *tgt1 = s_ss_state[1];
    *tgt2 = s_ss_state[2];
    *tgt3 = s_ss_state[3];

    /* 记录软启动后的输出(out) */
    soft_start_debug.out_rpm = s_ss_state[0];
}
