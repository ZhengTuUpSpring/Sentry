/**
  ****************************(C) COPYRIGHT 2024 征途****************************
  * @file       6020_driver.c/h
  * @brief
  *             这里是6020的驱动函数，通过pid控制控制电机.
  * @note
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Jan-29-2024    chenjiangnan
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2024 征途****************************
  */
#include "drive_6020.h"
#include "motor_pid.h"
#include "motor_data.h"
#include "can_config.h"
#include "fdcan.h"
#include "drive_4310.h"
#include "gimbal_task.h"
#include "struct_typedef.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

/* yaw 6020 电机实例 */
M6020_HandleTypeDef yaw_gimbal_motor;

/* yaw 摩擦补偿器实例 */
friction_compensation_t YAW_fric;

/* 调试用：锁存的目标基准角 / 当前摇杆偏移 */
float   yaw_base = -86.5f;
int16_t yaw_stick = 0;

/* 调试打印用（debug_test 结构，仅 current 字段） */
debug_test debugg;

/* ============ 摩擦补偿 ============ */
void friction_compensation_init(friction_compensation_t *compensation,
                                float coulomb_torque_nm,
                                float coulomb_bias_nm,
                                float viscous_coefficient_nm_per_rad_s,
                                float tanh_slope_s_per_rad,
                                float output_per_nm)
{
    if (compensation == NULL)
    {
        return;
    }

    compensation->coulomb_torque_nm                = coulomb_torque_nm;
    compensation->coulomb_bias_nm                  = coulomb_bias_nm;
    compensation->viscous_coefficient_nm_per_rad_s = viscous_coefficient_nm_per_rad_s;
    compensation->tanh_slope_s_per_rad             = tanh_slope_s_per_rad;
    compensation->output_per_nm                    = output_per_nm;
}

/* 返回前馈扭矩（coulomb+bias+viscous，未乘 output_per_nm），入参是 rpm */
float friction_compensation_calc_torque(const friction_compensation_t *compensation,
                                        float velocity_rpm)
{
    float sign;
    float neg;
    float result;

    if (compensation == NULL)
    {
        return 0.0f;
    }

    /* 速度方向符号：tanh 平滑，避免零速附近 bang-bang */
    sign = tanhf(compensation->tanh_slope_s_per_rad * velocity_rpm);
    /* 只在负向生效的偏置 */
    neg  = (velocity_rpm < 0.0f) ? 1.0f : 0.0f;

    result = compensation->coulomb_torque_nm * sign
           + compensation->coulomb_bias_nm * neg
           + compensation->viscous_coefficient_nm_per_rad_s * velocity_rpm;

    return result;
}

/* 返回前馈电流指令值（= calc_torque × output_per_nm），入参是 rpm */
float friction_compensation_calc_output(const friction_compensation_t *compensation,
                                        float velocity_rpm)
{
    float torque = friction_compensation_calc_torque(compensation, velocity_rpm);

    return torque * compensation->output_per_nm;
}

/* ============ 基础数据 ============ */
void M6020_GetBasicData(M6020_HandleTypeDef* device)
{
    if (device == NULL)
    {
        return;
    }

    /* 折返角：-180 ~ +180 */
    device->basic_data.ref_angle =
        ((device->basic_data.ecd / 8192.0f) * 360.0f) - 180.0f;
}

/* ============ PID 初始化 ============ */
void M6020_PID_Init(void)
{
    fp32 pid_position[3] = {0.0f};
    fp32 pid_speed[3]    = {0.0f};
    fp32 pid_current[3]  = {0.0f};

    memset(&yaw_gimbal_motor, 0, sizeof(M6020_HandleTypeDef));

    pid_position[0] = YAWM6020_POSITIONPID_KP;
    pid_position[1] = YAWM6020_POSITIONPID_KI;
    pid_position[2] = YAWM6020_POSITIONPID_KD;

    pid_speed[0] = YAWM6020_SPEEDPID_KP;
    pid_speed[1] = YAWM6020_SPEEDPID_KI;
    pid_speed[2] = YAWM6020_SPEEDPID_KD;

    pid_current[0] = YAWM6020_CURRENTPID_KP;
    pid_current[1] = YAWM6020_CURRENTPID_KI;
    pid_current[2] = YAWM6020_CURRENTPID_KD;

    PID_init(&yaw_gimbal_motor.position_control_data, PID_POSITION, pid_position, 30000.0f, 10000.0f);
    PID_init(&yaw_gimbal_motor.speed_control_data,    PID_POSITION, pid_speed,    16384.0f, 4000.0f);
    PID_init(&yaw_gimbal_motor.current_control_data,  PID_POSITION, pid_current,  16384.0f, 16384.0f);

    /* 位置环积分阈值 */
    yaw_gimbal_motor.position_control_data.integral_valve = YAW_INTERGRAL_VALVE_POS;
    /* 速度环积分阈值 */
    yaw_gimbal_motor.speed_control_data.integral_valve    = YAW_INTERGRAL_VALVE_SPEED;

    /* 摩擦补偿初始化 */
    friction_compensation_init(&YAW_fric,
                               0.0f,      /* coulomb_torque_nm */
                               0.0f,      /* coulomb_bias_nm */
                               0.0f,      /* viscous_coefficient_nm_per_rad_s */
                               10.0f,     /* tanh_slope_s_per_rad */
                               1.0f);     /* output_per_nm */
}

/* ============ 最短路径误差 ============ */
/* 目标角与当前角做最短角差折算（±180 内），返回折算后的目标角 */
float Yaw_ShortestError(float target_degree, float ref_degree)
{
    float diff = target_degree - ref_degree;

    while (diff > 180.0f)
    {
        diff -= 360.0f;
    }
    while (diff < -180.0f)
    {
        diff += 360.0f;
    }

    return ref_degree + diff;
}

/* ============ 旧版控制（保留，未删） ============ */
void Yaw_Motor_Control(float target_value)
{
    float ref_degree;
    float target_set;
    float target_rpm;
    float target_current;
    float filtered_speed;

    M6020_GetBasicData(&yaw_gimbal_motor);
    ref_degree = yaw_gimbal_motor.basic_data.ref_angle;

    /* 最短路径折算 */
    target_set = Yaw_ShortestError(target_value, ref_degree);

    /* 位置环 -> 目标转速 */
    target_rpm = PID_Calc(&yaw_gimbal_motor.position_control_data,
                          ref_degree,
                          target_set);

    /* 速度环 -> 电流（旧版带一阶低通滤波） */
    filtered_speed = yaw_gimbal_motor.basic_data.speed_rpm;
    target_current = YawSpeed_PID_Calc(&yaw_gimbal_motor.speed_control_data,
                                       filtered_speed,
                                       target_rpm,
                                       YAW_CTRL_PERIOD_S,
                                       1, 0, 1.0f,
                                       yaw_gimbal_motor.speed_control_data.max_iout);

    send_to_6020((int16_t)target_current);
}

void YAW_MOTOR(float target_speed)
{
    float filtered_speed;
    int16_t target_current;

    filtered_speed = yaw_gimbal_motor.basic_data.speed_rpm;

    target_current = YawSpeed_PID_Calc(&yaw_gimbal_motor.speed_control_data,
                                       filtered_speed,
                                       target_speed,
                                       YAW_CTRL_PERIOD_S,
                                       1, 0, 1.0f,
                                       yaw_gimbal_motor.speed_control_data.max_iout);

    send_to_6020(target_current);
}

void yaw_speed_test(float target_speed)
{
    send_to_6020((int16_t)target_speed);
}

/* ============ 遥控通道控制（旧版，保留） ============ */
void yaw_ch_control(int16_t ch)
{
    float target_set;

    yaw_stick = ch;

    if (ch > 10 || ch < -10)
    {
        target_set = yaw_base + (float)ch * 0.1f;
    }
    else
    {
        target_set = yaw_base;
    }

    Yaw_Motor_Control(target_set);
}

void yaw_ch_control_reset(void)
{
    yaw_base = yaw_gimbal_motor.basic_data.ref_angle;
    yaw_stick = 0;
}

/* ============ V2 控制：前馈 + 慢速区 + 软限位 ============ */
void Yaw_Motor_Control_V2(float target_position)
{
    float current_angle;
    float target_angle;
    float target_rpm;
    float target_current;
    float angle_error;
    float target;
    float feedforward_current = 0.0f;
    float static_boost = 0.0f;   /* 静摩擦起动助推电流：卡住时按目标方向补固定电流 */
    uint8_t at_position_deadband;

    /* 静摩擦助推锁存状态：方向 +1/-1，未激活=0 */
    static int8_t boost_active = 0;
    static int8_t boost_dir    = 0;
    uint8_t yaw_is_settled;      /* 到位判定：位置误差小 且 速度给定小 且 真实转速小 */
    uint8_t in_small_zone;       /* 场景 B：未到位但卡近零速（弱积分破静摩擦） */
    uint8_t speed_i_enable;      /* 速度环积分使能 */
    uint8_t speed_i_reset;       /* 速度环积分清零 */
    fp32    speed_i_gain;        /* 速度环积分增益缩放 */
    fp32    speed_i_limit;       /* 速度环 I 项限幅 */
    uint8_t dbg_flags = 0;

    /* 更新折返角（-180 ~ +180）并取当前角 */
    M6020_GetBasicData(&yaw_gimbal_motor);
    yaw_gimbal_motor.basic_data.ref_angle =
        ((yaw_gimbal_motor.basic_data.ecd / 8192.0f) * 360.0f) - 180.0f;
    current_angle = yaw_gimbal_motor.basic_data.ref_angle;

    /* 目标限幅：clamp 到软限位目标角，保证目标落在行程内、不贴机械挡块 */
    target_angle = Float_Limit(target_position,
                               YAW_TARGET_MIN_ANGLE_DEG,
                               YAW_TARGET_MAX_ANGLE_DEG);

    /* 目标被钳制标志（原始目标超出软限位范围） */
    if ((target_position > YAW_TARGET_MAX_ANGLE_DEG) ||
        (target_position < YAW_TARGET_MIN_ANGLE_DEG))
    {
        dbg_flags |= YAW_DBG_LIM_TARGET_CLAMP;
    }

    /* 位置环误差：直接差值（yaw 有机械限位，误差恒 <180°，无需最短路径回绕） */
    angle_error = target_angle - current_angle;
    debugerr.yaw_angle_error = angle_error;

    /* 位置环：输出目标转速(rpm) */
    target_rpm = PID_Calc(&yaw_gimbal_motor.position_control_data,
                          current_angle,
                          target_angle);
    debugerr.yaw_pos_pid_raw = target_rpm;   /* 位置环原始输出（慢速区缩放/限速前） */

    /* 慢速区软着陆：误差小于 SLOW_ZONE 时按比例降速，避免到位前来回磕 */
    if (fabsf(angle_error) < YAW_V2_SLOW_ZONE_DEG)
    {
        target_rpm *= fabsf(angle_error) / YAW_V2_SLOW_ZONE_DEG;
    }

    /* 限速标志：限幅前判断是否超 ±MAX_RPM（慢速区缩放后仍超限才置位） */
    if ((target_rpm > YAW_V2_MAX_RPM) || (target_rpm < -YAW_V2_MAX_RPM))
    {
        dbg_flags |= YAW_DBG_LIM_SPEED_CLAMP;
    }
    target_rpm = Float_Limit(target_rpm, -YAW_V2_MAX_RPM, YAW_V2_MAX_RPM);

    /* 软死区：输出不再清零（清零会在边界产生 3Hz 极限环），只置标志 + 冻结积分 */
    at_position_deadband = (fabsf(angle_error) < YAW_V2_POS_DEADBAND_DEG);
    if (at_position_deadband != 0U)
    {
        dbg_flags |= YAW_DBG_LIM_POS_DEADBAND;
    }

    /* ===== 速度环积分泄放：外层三分场景判定 =====
       场景 A(已到位)：位置误差小 + 速度给定小 + 真实转速小 → 清积分
       场景 B(未到位但卡近零速)：位置没到位、位置环只给了小速度、电机还没转起来
             → 弱积分破静摩擦(低增益 + I 项小限幅)，不靠积分硬顶，是否再给
                更大低速指令交回位置环
       场景 C(正常运动)：其余 → 正常积分 */
    yaw_is_settled =
        (fabsf(angle_error) < YAW_SETTLED_ANGLE_DEG) &&
        (fabsf(target_rpm)    < YAW_SETTLED_SPEED_REF_RPM) &&
        (fabsf(yaw_gimbal_motor.basic_data.speed_rpm) < YAW_SETTLED_SPEED_FDB_RPM);

    in_small_zone =
        (fabsf(target_rpm) < YAW_SPEED_I_SMALL_ZONE_RPM) &&
        (fabsf(yaw_gimbal_motor.basic_data.speed_rpm) < YAW_SETTLED_SPEED_FDB_RPM);

    if (yaw_is_settled != 0U)
    {
        /* 场景 A：已到位 → 清积分 */
        speed_i_reset  = 1;
        speed_i_enable = 0;
    }
    else if (in_small_zone != 0U)
    {
        /* 场景 B：未到位但卡在近零速 → 弱积分破静摩擦 */
        speed_i_reset  = 0;
        speed_i_enable = 1;
    }
    else
    {
        /* 场景 C：正常运动 → 正常积分 */
        speed_i_reset  = 0;
        speed_i_enable = 1;
    }

    /* 场景 B 用低增益 + I 项小限幅，其余场景用正常增益 + max_iout */
    if (in_small_zone != 0U && yaw_is_settled == 0U)
    {
        speed_i_gain  = YAW_SPEED_I_SMALL_GAIN;
        speed_i_limit = YAW_SPEED_I_SMALL_LIMIT;
    }
    else
    {
        speed_i_gain  = 1.0f;
        speed_i_limit = yaw_gimbal_motor.speed_control_data.max_iout;
    }

    /* 软死区内冻结积分（不累积，也不清状态） */
    if (at_position_deadband != 0U)
    {
        speed_i_enable = 0;
    }

    /* 速度环：输出电流指令（这里直接用 speed_rpm，不做额外低通，原 V1 才滤波） */
    target_current = YawSpeed_PID_Calc(&yaw_gimbal_motor.speed_control_data,
                                       yaw_gimbal_motor.basic_data.speed_rpm,
                                       target_rpm,
                                       YAW_CTRL_PERIOD_S,
                                       speed_i_enable,
                                       speed_i_reset,
                                       speed_i_gain,
                                       speed_i_limit);

    if (yaw_is_settled != 0U)
    {
        /* 到位状态：优先级高于静摩擦助推，强制清锁存 */
        boost_active = 0;
        boost_dir    = 0;
        static_boost = 0.0f;
    }
    else
    {
        float actual_abs = fabsf(yaw_gimbal_motor.basic_data.speed_rpm);
        float target_abs = fabsf(target_rpm);
        float err_abs    = fabsf(angle_error);
        int8_t cur_dir   = (target_rpm >= 0.0f) ? 1 : -1;
        uint8_t at_limit = 0;

        /* 已抵达软限位：当前角已贴到软限位值，且位置环仍朝限位外顶 */
        if (cur_dir > 0)
        {
            at_limit = (current_angle >= (YAW_TARGET_MAX_ANGLE_DEG - 0.1f));
        }
        else
        {
            at_limit = (current_angle <= (YAW_TARGET_MIN_ANGLE_DEG + 0.1f));
        }

        if (boost_active != 0)
        {
            /* 已激活：满足任一退出条件则撤除 */
            if ((actual_abs >= YAW_BOOST_ACTUAL_RPM_OFF) ||
                (err_abs < YAW_FRICTION_EXIT_ERR) ||
                (cur_dir != boost_dir) ||
                (target_abs < YAW_BOOST_TARGET_RPM_OFF) ||
                (at_limit != 0U))
            {
                boost_active = 0;
                boost_dir    = 0;
            }
        }
        else
        {
            /* 未激活：满足全部开启条件才锁存方向并开启 */
            if ((target_abs >= YAW_BOOST_TARGET_RPM_ON) &&
                (actual_abs <= YAW_BOOST_ACTUAL_RPM_ON) &&
                (err_abs > YAW_FRICTION_ENTER_ERR) &&
                (at_limit == 0U))
            {
                boost_active = 1;
                boost_dir    = cur_dir;
            }
        }

        /* 根据锁存方向输出助推电流 */
        if (boost_active != 0)
        {
            static_boost = (boost_dir > 0)
                           ? YAW_STATIC_FRICTION_CURRENT_POS
                           : -YAW_STATIC_FRICTION_CURRENT_NEG;
        }
        else
        {
            static_boost = 0.0f;
        }
    }

    debugerr.yaw_speed       = target_rpm;
    debugerr.yaw_pid_current = target_current;   /* 补偿前电流 */
    debugerr.yaw_speed_error = target_rpm - (float)yaw_gimbal_motor.basic_data.speed_rpm;
    debugerr.yaw_speed_pout  = yaw_gimbal_motor.speed_control_data.Pout;
    debugerr.yaw_speed_iout  = yaw_gimbal_motor.speed_control_data.Iout;

    feedforward_current = friction_compensation_calc_output(&YAW_fric, target_rpm);
    /* yaw_fir 现在打印的是静摩擦起动助推值（friction_compensation 仍全 0 未启用） */
    debugerr.yaw_fir = static_boost;

    target = target_current + feedforward_current + static_boost;
    debugerr.yaw_pre_limit_current = target;   /* 限幅前输出：PID + 前馈 + 静摩擦助推 */

    /* 电流限幅标志：限幅前判断是否超 ±MAX_CURRENT */
    if ((target > YAW_V2_MAX_CURRENT) || (target < -YAW_V2_MAX_CURRENT))
    {
        dbg_flags |= YAW_DBG_LIM_CURRENT_CLAMP;
    }
    /* 电流限幅 */
    target = Float_Limit(target, -YAW_V2_MAX_CURRENT, YAW_V2_MAX_CURRENT);

    debugerr.yaw_send_current = target;   /* 补偿后电流（限幅后） */

    /* 限幅/死区调试标志出口：把本拍触发的受限状态存进 debugerr，供打印观察 */
    debugerr.yaw_limit_flags = dbg_flags;

    send_to_6020((int16_t)target);
}

/* ============ 扫描控制 ============ */
void Yaw_Scan_Control(void)
{
    static float   scan_target = 0.0f;
    static int8_t  scan_dir    = 1;
    static uint8_t seeded      = 0;

    if (seeded == 0)
    {
        scan_target = yaw_gimbal_motor.basic_data.ref_angle;
        seeded = 1;
    }

    scan_target += (float)scan_dir * YAW_SCAN_STEP_DEG;

    if (scan_target >= YAW_SCAN_MAX_ANGLE_DEG)
    {
        scan_target = YAW_SCAN_MAX_ANGLE_DEG;
        scan_dir = -1;
    }
    else if (scan_target <= YAW_SCAN_MIN_ANGLE_DEG)
    {
        scan_target = YAW_SCAN_MIN_ANGLE_DEG;
        scan_dir = 1;
    }

    Yaw_Motor_Control_V2(scan_target);
}

