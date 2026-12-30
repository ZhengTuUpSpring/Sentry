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
#ifndef __6020_DRIVER_H
#define __6020_DRIVER_H

#include "main.h"
#include "motor_data.h"
#include "motor_pid.h"
 //206的6020电机参数
///*YAW轴pid参数相关宏定义*/			  
#define YAWM6020_POSITIONPID_KP   4.5f //1.6f//1.1f//1.0f//2.0f//1.0f//5.0f	    //1.0f
#define YAWM6020_POSITIONPID_KI  0.0f
#define YAWM6020_POSITIONPID_KD  85.0f //25.0f//30.0f//10.0f30.0f//65.0f	     //4
#define YAWM6020_SPEEDPID_KP      85.0f //75.0f//85.0f//60.0f     
#define YAWM6020_SPEEDPID_KI     2.5f //2.5f//3.0f//1.0f    
#define YAWM6020_SPEEDPID_KD    0.0f//0.0f//20.0f   
#define YAWM6020_CURRENTPID_KP 1.0f
#define YAWM6020_CURRENTPID_KI 0.0f
#define YAWM6020_CURRENTPID_KD 0.0f
//#define YAW_INTERGRAL_VALVE 1

//205的6020电机参数
/*YAW轴pid参数相关宏定义*/		//带裁判系统		  
//#define YAWM6020_POSITIONPID_KP  2.0f //3.0f//1.0f	    //1.0f
//#define YAWM6020_POSITIONPID_KI  0.0f
//#define YAWM6020_POSITIONPID_KD  10.0f//59.5f//1.0f//4.0f	     //4
//#define YAWM6020_SPEEDPID_KP      240.0f      //330.0f		  //530.0 
//#define YAWM6020_SPEEDPID_KI     22.0f     //20.0f
//#define YAWM6020_SPEEDPID_KD     0.0f//2.0f      //20.0f     //20
//#define YAWM6020_CURRENTPID_KP 1.0f
//#define YAWM6020_CURRENTPID_KI 0.0f
//#define YAWM6020_CURRENTPID_KD 0.0f
#define YAW_INTERGRAL_VALVE_SPEED 30.0f
#define YAW_INTERGRAL_VALVE_POS 1.0f

#define YAW_SPEEDKF 1.0f
#define PITCH_INTERGRAL_VALVE 60					//100

/* speed_rpm 一阶低通滤波：截止频率(Hz) 与控制周期(s) */
#define YAW_SPEED_LPF_FC      40.0f      // 截止频率 40Hz（30~50 可调）
#define YAW_CTRL_PERIOD_S     0.002f    
/* 一阶低通系数：alpha = 2*pi*fc*Ts / (2*pi*fc*Ts + 1) */
#define YAW_SPEED_LPF_ALPHA   (2.0f * 3.14159265358979f * YAW_SPEED_LPF_FC * YAW_CTRL_PERIOD_S \
                              / (2.0f * 3.14159265358979f * YAW_SPEED_LPF_FC * YAW_CTRL_PERIOD_S + 1.0f))

/* 6020 电机相对 ID 到反馈 CAN ID 的偏移：motor_id=1 -> 0x205, motor_id=2 -> 0x206 */
#define M6020_FEEDBACK_ID_BASE  0x204
/* 6020 相对电机 ID */
#define M6020_YAW_MOTOR_ID      0x01
#define M6020_PITCH_MOTOR_ID    0x02
/* 3508/2006/6020 编码器一圈的刻度数（0~8191），用于 ecd 转连续角度 */
#define MOTOR_ECD_RANGE         8192.0f

/* ============ yaw V2 控制：前馈 + 慢速区 + 软限位保护 ============
   新增的备用控制函数，**不改动原来的 Yaw_Motor_Control()**。
   要用时把 gimbal_task 里的调用名换成 Yaw_Motor_Control_V2 即可。
   电流单位都是 6020 的 CAN 指令值：满量程 16384 ≈ 3A */
#define YAW_V2_SLOW_ZONE_DEG       2.0f      /* 误差小于此值按比例降速，软着陆 */
#define YAW_V2_MAX_RPM             70.0f    /* 位置环输出限速(rpm)，6020 上限 320 */
#define YAW_V2_POS_DEADBAND_DEG    1.5f      /* 软死区阈值：误差小于此值时冻结积分、置标志 */
#define YAW_V2_MAX_CURRENT         16384.0f  /* 电流限幅 */

/* 摩擦补偿调试打印周期(ms) */
#define YAW_FRIC_PRINT_MS          20U

/* ============ yaw 到位判定（速度环积分泄放外层判据） ============
   外层(Yaw_Motor_Control_V2)据此算 yaw_is_settled，再驱动速度环的
   i_reset/i_enable 控制位。三个条件同时满足才算"到位"：
     1. 位置误差足够小（角度到位）
     2. 速度给定足够小（位置环已不再要速度）
     3. 真实转速足够小（电机已停稳） */
#define YAW_SETTLED_ANGLE_DEG      0.5f      /* 位置误差阈值(度) */
#define YAW_SETTLED_SPEED_REF_RPM  3.0f      /* 速度给定阈值(rpm) */
#define YAW_SETTLED_SPEED_FDB_RPM  5.0f      /* 真实转速阈值(rpm) */

/* ============ yaw 速度环积分泄放：场景 B 弱积分破静摩擦 ============
   未到位、位置环只给了小速度(在 SMALL_ZONE 内)、且电机还没转起来时，
   用低增益 + I 项独立小限幅，让积分只提供"破静摩擦的一小口力"，
   不靠它硬顶位置误差；是否再给更大低速指令由位置环决定。 */
#define YAW_SPEED_I_SMALL_ZONE_RPM 8.0f      /* 场景 B 判定：速度给定低于此值(rpm)；需>日志平台段的7rpm */
#define YAW_SPEED_I_SMALL_GAIN     0.3f      /* 场景 B 积分增益缩放 */
#define YAW_SPEED_I_SMALL_LIMIT    1500.0f   /* 场景 B 的 I 项独立限幅(电流指令值，约 0.27A) */

#define YAW_STATIC_FRICTION_CURRENT_POS 650.0f  /* 正向起动助推电流(指令值) */
#define YAW_STATIC_FRICTION_CURRENT_NEG 700.0f  /* 负向起动助推电流(指令值，负向阻力偏大) */
#define YAW_BOOST_TARGET_RPM_ON        4.0f    /* 开启门槛：目标转速高于此值(rpm)才允许开启 */
#define YAW_BOOST_ACTUAL_RPM_ON        2.0f    /* 开启门槛：真实转速低于此值(rpm)才算卡住 */
#define YAW_BOOST_ACTUAL_RPM_OFF       5.0f    /* 退出门槛：真实转速高于此值(rpm)立即撤除 */
#define YAW_BOOST_TARGET_RPM_OFF       1.0f    /* 退出门槛：目标转速低于此值(rpm)撤除 */

#define YAW_FRICTION_ENTER_ERR   0.50f   /* |位置误差|大于此值(度)：允许开启破静摩擦 */
#define YAW_FRICTION_EXIT_ERR    0.25f   /* |位置误差|小于此值(度)：强制关闭补偿 */

extern void yaw_speed_test(float target_speed);
enum CAN_CMD_MODE{
	 CAN_CMD_VOLTAGE=0xFF,
	 CAN_CMD_CURRENT=0xFE
};
 extern void yaw_ch_control_reset(void);
extern void yaw_ch_control(int16_t ch);

/* 调试用：Watch 这两个变量定位“松手回原位”问题
   yaw_base  = 锁存的目标基准角（松手后应该保持不动）
   yaw_stick = 当前摇杆偏移（回中后必须变成 0，不变成 0 说明死区不够大） */
extern float   yaw_base;
extern int16_t yaw_stick;

/**
  * @func			void Yaw_Motor_Control_V2(float target_position)
  * @brief          yaw 位置+速度串级控制的 V2 版：在前馈、慢速区软着陆、
  *                 （可选）软限位保护。**不影响原来的 Yaw_Motor_Control()**。
  *                 结构同原版，多出来的是：
  *                   1. 误差小于 SLOW_ZONE 时按比例降速，避免贴目标时来回磕
  *                   2. 静摩擦前馈 + 速度前馈，带死区线性过渡，消除 bang-bang
  *                   3. 目标先按最短路径折算，再做（可选的）限幅
  * @param[in]      target_position:目标角度（度），可超出 ±180
  * @retval         none
  */
extern void Yaw_Motor_Control_V2(float target_position);
typedef struct{
	
	uint8_t motor_id;//电机id
	
	enum CAN_CMD_MODE cmd_mode;
	
	motor_measure_t basic_data;//电流，速度，温度
	
	pid_type_def  position_control_data;//位置环pid相关参数
	
	pid_type_def  speed_control_data;//速度环pid相关参数
	
	pid_type_def  current_control_data;//电压环pid相关参数
	
	
}M6020_HandleTypeDef;

typedef struct{
	
float current;	
	
}debug_test;
extern debug_test debugg;


/**
  * @func			void M6020_GetBasicData(M6020_HandleTypeDef* device)
  * @brief          获取6020电机相关参数
  * @param[in]      device:6020电机句柄
  * @retval         none
  */
void M6020_GetBasicData(M6020_HandleTypeDef* device);

/**
  * @func			void M6020_PID_Init(void)
  * @brief          用宏定义的 PID 参数初始化 yaw_gimbal_motor 三环（位置->速度->电流）
  * @retval         none
  */
void M6020_PID_Init(void);

/* yaw 6020 电机实例（在 drive_6020.c 中定义），接收解析直接写其 basic_data */
extern M6020_HandleTypeDef yaw_gimbal_motor;

extern void Yaw_Motor_Control(float taeget_value);
extern  void YAW_MOTOR(float target_speed);

/**
 * @brief  yaw 扫描：在机械行程内以固定步进往返扫描（gimbal_task 每 5ms 调一次）
 * @note   每拍目标角 += YAW_SCAN_STEP_DEG，到端点自动反向；
 *         内部调用 Yaw_Motor_Control_V2() 走位置环。上电首拍从当前位置起扫。
 */
extern void Yaw_Scan_Control(void);

typedef struct
{
    float coulomb_torque_nm;
    float coulomb_bias_nm;              /* 方向偏置：只在负向生效的额外补偿量。
                                           bias>0 = 负向多补（抵消负向偏大的摩擦）；
                                           bias<0 = 正向多补。单位同 coulomb。 */
    float viscous_coefficient_nm_per_rad_s;
    float tanh_slope_s_per_rad;
    float output_per_nm;
} friction_compensation_t;

extern void friction_compensation_init(friction_compensation_t *compensation,
                                float coulomb_torque_nm,
                                float coulomb_bias_nm,
                                float viscous_coefficient_nm_per_rad_s,
                                float tanh_slope_s_per_rad,
                                float output_per_nm);

/* 返回前馈扭矩（coulomb+bias+viscous，未乘 output_per_nm），入参是 rpm */
extern float friction_compensation_calc_torque(const friction_compensation_t *compensation,
                                        float velocity_rpm);

/* 返回前馈电流指令值（= calc_torque × output_per_nm），入参是 rpm */
extern float friction_compensation_calc_output(const friction_compensation_t *compensation,
                                        float velocity_rpm);

extern friction_compensation_t YAW_fric;

/* 位标志定义（limit_flags 各位）
   由 Yaw_Motor_Control_V2 内累加进 dbg_flags，最终存到 debugerr.yaw_limit_flags，
   调试打印出口在 receive_task.c（默认注释，需要时取消注释）。
   每个 bit 表示 yaw 本拍触发了哪种受限状态，用于判断"云台为什么没到目标"。 */
#define YAW_DBG_LIM_TARGET_CLAMP  0x01u   /* bit0：目标角被软限位钳制（超出 ±133°~-58°） */
#define YAW_DBG_LIM_SPEED_CLAMP   0x02u   /* bit1：位置环输出触发限速（±YAW_V2_MAX_RPM=70rpm） */
#define YAW_DBG_LIM_CURRENT_CLAMP 0x04u   /* bit2：电流触发限幅（±YAW_V2_MAX_CURRENT=16384） */
#define YAW_DBG_LIM_POS_DEADBAND  0x08u   /* bit3：在软死区内(|err|<1.5°)，积分冻结、输出连续 */

#endif
