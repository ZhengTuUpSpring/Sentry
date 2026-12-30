#ifndef __M3508_H
#define __M3508_H
#include "main.h"
#include "stdbool.h"
#include "motor_data.h"
#include "motor_pid.h"

#define FRICTION_ID2_SPEEDPID_POSITION_KP   17.0f
#define FRICTION_ID2_SPEEDPID_POSITION_KI   0.1f
#define FRICTION_ID2_SPEEDPID_POSITION_KD   0.0f

#define FRICTION_ID3_SPEEDPID_POSITION_KP   8.0f
#define FRICTION_ID3_SPEEDPID_POSITION_KI   0.1f
#define FRICTION_ID3_SPEEDPID_POSITION_KD   0.0f
	
#define FRICTION_ID2_POSPID_POSITION_KP 5.0f
#define FRICTION_ID2_POSPID_POSITION_KI 0.0f
#define FRICTION_ID2_POSPID_POSITION_KD 0.0f
	 
#define FRICTION_ID3_POSPID_POSITION_KP 5.0f
#define FRICTION_ID3_POSPID_POSITION_KI 0.0f
#define FRICTION_ID3_POSPID_POSITION_KD 0.0f

typedef struct
{
    uint8_t motor_id;
    motor_measure_t basic_data;   
    pid_type_def speed_control_data;
    pid_type_def currrent_control_data;
		pid_type_def postion_control_data;
	
} M3508_HandleTypeDef;
extern M3508_HandleTypeDef friction_left;
extern M3508_HandleTypeDef friction_right;

#define FRICTION_ESC_ID_L  2
#define FRICTION_ESC_ID_R  3

void M3508_MotorPID_Init(void);

extern float LPF_FirstOrder(float input, float output_last, float alpha);

#endif
