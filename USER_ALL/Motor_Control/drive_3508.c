#include "drive_3508.h"
#include "string.h"
#include "stdbool.h"
#include "can_config.h"
M3508_HandleTypeDef friction_left;
M3508_HandleTypeDef friction_right;

void M3508_MotorPID_Init(void)
{
	PID_clear(&friction_left.speed_control_data);
	PID_clear(&friction_right.speed_control_data);
	
	PID_clear(&friction_left.postion_control_data);
	PID_clear(&friction_right.postion_control_data);
	
	fp32 PID_SPEED_left[3]={0};//速度环pid参数
	fp32 PID_3508POSITION_left[3]={0};
	
	fp32 PID_SPEED_right[3]={0};//速度环pid参数
	fp32 PID_3508POSITION_right[3]={0};	
	
	PID_SPEED_left[0]=FRICTION_ID2_SPEEDPID_POSITION_KP;
	PID_SPEED_left[1]=FRICTION_ID2_SPEEDPID_POSITION_KI;	
	PID_SPEED_left[2]=FRICTION_ID2_SPEEDPID_POSITION_KD;	
	
	PID_3508POSITION_left[0]=FRICTION_ID2_POSPID_POSITION_KP;
	PID_3508POSITION_left[1]=FRICTION_ID2_POSPID_POSITION_KI;	
	PID_3508POSITION_left[2]=FRICTION_ID2_POSPID_POSITION_KD;

	PID_SPEED_right[0]=FRICTION_ID3_SPEEDPID_POSITION_KP;
	PID_SPEED_right[1]=FRICTION_ID3_SPEEDPID_POSITION_KI;	
	PID_SPEED_right[2]=FRICTION_ID3_SPEEDPID_POSITION_KD;	
	
	PID_3508POSITION_right[0]=FRICTION_ID3_POSPID_POSITION_KP;
	PID_3508POSITION_right[1]=FRICTION_ID3_POSPID_POSITION_KI;	
	PID_3508POSITION_right[2]=FRICTION_ID3_POSPID_POSITION_KD;
	
	PID_init(&friction_left.speed_control_data,PID_POSITION,PID_SPEED_left,8192,800);
	PID_init(&friction_left.postion_control_data,PID_POSITION,PID_3508POSITION_left,8192,800);
	
	PID_init(&friction_right.speed_control_data,PID_POSITION,PID_SPEED_right,8192,800);
	PID_init(&friction_right.postion_control_data,PID_POSITION,PID_3508POSITION_right,8192,800);
		
}
float LPF_FirstOrder(float input, float output_last, float alpha)
{
    /* 参数保护，防止 alpha 越界导致系统不稳定 */
    if (alpha < 0.0f) alpha = 0.0f;
    if (alpha > 1.0f) alpha = 1.0f;

    return (1.0f - alpha) * input + alpha * output_last;
}