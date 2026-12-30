/**
  ****************************(C) COPYRIGHT 2016 DJI****************************
  * @file       pid.c/h
  * @brief      pid实现函数，包括初始化，PID计算函数，
  * @note       
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. 完成
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2016 DJI****************************
  */
#ifndef PID_H
#define PID_H
#include "struct_typedef.h"
enum PID_MODE
{
    PID_POSITION = 0,
    PID_DELTA,
	PID_SPEED,
	PID_CURRENT,
};

 #define PID_D_FILTER_NUM 5   // 建议先用 3~7，越大越稳但响应越慢

typedef struct
{
    // 你原来的成员
    fp32 Kp;
    fp32 Ki;
    fp32 Kd;

    fp32 set;
    fp32 fdb;
    fp32 error[3];
    fp32 Pout;
    fp32 Iout;
    fp32 Dout;
    fp32 Fout;
    fp32 out;

    fp32 max_out;
    fp32 max_iout;
    uint8_t mode;

    fp32 Dbuf[3];
    fp32 front_K;
    fp32 integral_valve;

    // 新增：D项平均滤波
    fp32 d_filter_buf[PID_D_FILTER_NUM];
    fp32 d_filter_sum;
    uint8_t d_filter_index;
    uint8_t d_filter_count;
    uint8_t d_filter_enable;

} pid_type_def;
#define LimitMax(input, max)   \
    {                          \
        if (input > max)       \
        {                      \
            input = max;       \
        }                      \
        else if (input < -max) \
        {                      \
            input = -max;      \
        }                      \
    }
extern  fp32 PID_D_AverageFilter(pid_type_def *pid, fp32 d_raw);
/**
  * @brief          pid struct data init
  * @param[out]     pid: PID struct data point
  * @param[in]      mode: PID_POSITION: normal pid
  *                 PID_DELTA: delta pid
  * @param[in]      PID: 0: kp, 1: ki, 2:kd
  * @param[in]      max_out: pid max out
  * @param[in]      max_iout: pid max iout
  * @retval         none
  */
/**
  * @brief          pid struct data init
  * @param[out]     pid: PID结构数据指针
  * @param[in]      mode: PID_POSITION:普通PID
  *                 PID_DELTA: 差分PID
  * @param[in]      PID: 0: kp, 1: ki, 2:kd
  * @param[in]      max_out: pid最大输出
  * @param[in]      max_iout: pid最大积分输出
  * @retval         none
  */
extern void PID_init(pid_type_def *pid, uint8_t mode, const fp32 PID[3], fp32 max_out, fp32 max_iout);
extern void PID_initwithkf(pid_type_def *pid, uint8_t mode, const fp32 PID[3],fp32 KF, fp32 max_out, fp32 max_iout);
/**
  * @brief          pid calculate 
  * @param[out]     pid: PID struct data point
  * @param[in]      ref: feedback data 
  * @param[in]      set: set point
  * @retval         pid out
  */
/**
  * @brief          pid计算
  * @param[out]     pid: PID结构数据指针
  * @param[in]      ref: 反馈数据
  * @param[in]      set: 设定值
  * @retval         pid输出
  */
extern fp32 PID_calc(pid_type_def *pid, fp32 ref, fp32 set);

/**
  * @brief          pid out clear
  * @param[out]     pid: PID struct data point
  * @retval         none
  */
/**
  * @brief          pid 输出清除
  * @param[out]     pid: PID结构数据指针
  * @retval         none
  */
extern void PID_clear(pid_type_def *pid);

extern int16_t PID_Calc(pid_type_def *pid, fp32 ref, fp32 set);

extern int16_t M3508_PID_Calc(pid_type_def *pid, fp32 ref, fp32 set);

/**
  * @brief  yaw 6020 速度环专用 PID（积分项乘 dt + 积分保护 + 外层控制）
  * @param  pid      : PID 结构体指针(6020 速度环)
  * @param  ref      : 反馈转速 (RPM)
  * @param  set      : 目标转速 (RPM)
  * @param  dt       : 控制周期 (s)，yaw 用 YAW_CTRL_PERIOD_S = 0.005f
  * @param  i_enable : 积分使能，1=正常积分，0=本拍不累积积分(保留当前 Iout)
  * @param  i_reset  : 积分清零，1=本拍 Iout 置 0（优先级高于 i_enable）
  * @param  i_gain   : 积分增益缩放(0~1)，用于"弱积分破静摩擦"场景(B=0.3/C=1.0)
  * @param  i_limit  : 本拍 I 项限幅(独立于 max_iout)，场景 B 用小值限制积分堆叠
  * @retval PID 输出(电流指令,已按 max_out 限幅)
  * @note   积分保护：
  *          1. 积分项乘 dt：Iout += Ki * error * dt * i_gain
  *          2. I 项限幅：LimitMax(Iout, i_limit)（外层按场景传入）
  *          3. 输出饱和时停止向饱和方向积分（退饱和放行）
  *          4. 误差窗口门：误差过大且非退饱和方向时冻结积分
  *         "是否到位 / 是否弱积分破摩擦"由外层(Yaw_Motor_Control_V2)判断后
  *         经 i_reset/i_enable/i_gain/i_limit 传入，本函数不做语义猜测。
  */
extern int16_t YawSpeed_PID_Calc(pid_type_def *pid, fp32 ref, fp32 set, fp32 dt,
                                 uint8_t i_enable, uint8_t i_reset,
                                 fp32 i_gain, fp32 i_limit);
#endif
