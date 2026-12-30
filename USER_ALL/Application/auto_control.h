#ifndef __AUTOCONTROL_H
#define __AUTOCONTROL_H

#include "main.h"
#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "task.h"
#include "queue.h"

typedef struct{
	struct{
		double linear_x;
		double linear_y;
		double rotate_z;
	}datafloat_t;
	
	struct{
		int16_t linear_x;
		int16_t linear_y;
		int16_t rotate_z;
	}dataint16_t;

}Nav_DataHandle_t;

typedef enum{
  AUTO_AIM_LOSE=0,
  AUTO_AIM_GET=1,
  AUTO_AIM_SHOOT_TURN_OFF=2,
  AUTO_AIM_SHOOT_TURN_ON=3,
	
}AutoAim_Signal;

typedef struct{
	//云台偏移量数据
	struct{
		float d_yaw;
		float d_pitch;
		float distance;
		float last_d_yaw;
		float last_d_pitch;
	}datafloat;
	
	struct{
		int16_t d_yaw;
		int16_t d_pitch;
		int16_t distance;
		int16_t last_d_yaw;
		int16_t last_d_pitch;
	}dataint16_t;
	
	//自瞄识别信号
	uint8_t aim_signal;
	//发射信号
	uint8_t shoot_signal;
	//连续未识别帧计数（丢失去抖用；放在结构体里而不是函数内 static，
	//这样多实例互不干扰，调试时也能直接在结构体上看到）
	uint16_t lose_cnt;
	
}AutoAim_DataHandle_t;

extern Nav_DataHandle_t auto_nav;
extern AutoAim_DataHandle_t auto_aim;

extern void AutoControl_Init(void);

#define AIM_LOSE_DEBOUNCE_FRAMES  10U   /* 连续 10 帧 LOSE 才判定丢失（按帧计数，实际时长 = 10 / 视觉帧率） */

extern void autoaim_message_get(AutoAim_DataHandle_t *auto_aimdata,uint8_t *data);
extern volatile uint32_t auto_aim_rx_seq ;
extern volatile uint32_t auto_aim_last_rx_tick;

extern AutoAim_Signal GetAutoAIM(void);
#endif
