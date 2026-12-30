#ifndef __MOTOR_DATA_H
#define __MOTOR_DATA_H

#include "main.h"

typedef struct
{
	uint16_t ecd;			//机械转角
	int16_t speed_rpm;  	//电机转速
	int16_t given_current;	//扭矩电流
	uint8_t temperate;		//温度
	int16_t last_ecd;		//上一次机械转角
	float ref_angle;    //当前角度
	
	 float   filtered_speed;   //摩擦轮滤波专用 

} motor_measure_t;

extern void DJImotor_ID_set(uint8_t fri_left,uint8_t fri_right,uint8_t trigger,uint8_t yaw);
typedef struct
{
	float pitch_target;
	float yaw_target;
	float pitch_speed;
	float yaw_speed;
	float yaw_fir;          /* 摩擦前馈输出（电流指令单位） */
	float yaw_pid_current;  /* 速度环原始输出（补偿前电流） */
	float yaw_pre_limit_current; /* 限幅前输出（PID + 前馈 + 静摩擦助推） */
	float yaw_send_current; /* 最终发送电流（补偿后，= pid + 前馈，限幅后） */
	float yaw_set;
	float pitch_set;
	float yaw_target_cur;
	/* yaw V2 调试快照（在 Yaw_Motor_Control_V2 同一拍内写入，供 debug_task 打印） */
	float yaw_angle_error;   /* 位置环角度误差(度) */
	float yaw_pos_pid_raw;   /* 位置环 PID 原始输出（慢速区缩放/限速前，单位 rpm） */
	float yaw_speed_error;   /* 速度环误差 = target_rpm - actual_rpm */
	float yaw_speed_pout;    /* 速度环 P 项输出 */
	float yaw_speed_iout;    /* 速度环 I 项输出 */
	uint8_t yaw_limit_flags; /* yaw 限幅/死区调试标志（位掩码，见 YAW_DBG_LIM_* 宏） */
}debug;
extern debug debugerr;
#endif
