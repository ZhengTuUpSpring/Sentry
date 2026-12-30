#include "auto_control.h"
#include <math.h>
Nav_DataHandle_t auto_nav;
AutoAim_DataHandle_t auto_aim;

AutoAim_Signal GetAutoAIM(void)
{
	if(auto_aim.aim_signal == AUTO_AIM_GET)//识别到装甲板
	{
		return AUTO_AIM_GET;
	}
	else//没有识别到装甲板
	{
		return AUTO_AIM_LOSE;
	}
}
volatile uint32_t auto_aim_rx_seq = 0;
volatile uint32_t auto_aim_last_rx_tick = 0;

void AutoControl_Init(void)
{
	auto_aim.datafloat.d_pitch=0;//偏移量初始化为零
	auto_aim.datafloat.d_yaw=0;//偏移量初始化为零
	auto_aim.datafloat.distance = 0;
	auto_aim.dataint16_t.d_pitch=0;//偏移量初始化为零
	auto_aim.dataint16_t.d_yaw=0;//偏移量初始化为零
	auto_aim.dataint16_t.distance = 0;
	auto_aim.aim_signal=AUTO_AIM_LOSE;//接收信号初始化为丢失目标
	auto_aim.shoot_signal=0;//发射信号初始化为关闭
	auto_aim.lose_cnt=0;//丢失去抖计数清零

}
void autoaim_message_get(AutoAim_DataHandle_t *auto_aimdata,uint8_t *data)
{
	int16_t raw_yaw   = (int16_t)(data[0] << 8 | data[1]);
	int16_t raw_pitch = (int16_t)(data[2] << 8 | data[3]);
	uint16_t raw_aim   = (uint16_t)(data[4] << 8 | data[5]);
	uint16_t raw_shoot = (uint16_t)(data[6] << 8 | data[7]);

	auto_aimdata->datafloat.last_d_yaw   = auto_aimdata->datafloat.d_yaw;
	auto_aimdata->datafloat.last_d_pitch = auto_aimdata->datafloat.d_pitch;

	if (raw_aim == 1)
	{
		auto_aimdata->lose_cnt = 0;
		auto_aimdata->aim_signal = AUTO_AIM_GET;		
	}
	else 
   {
		if (auto_aimdata->lose_cnt < AIM_LOSE_DEBOUNCE_FRAMES)
		{
			auto_aimdata->lose_cnt++;
		}
		if (auto_aimdata->lose_cnt >= AIM_LOSE_DEBOUNCE_FRAMES)
		{
			auto_aimdata->aim_signal = AUTO_AIM_LOSE;
		}
		else {
			auto_aimdata->aim_signal = AUTO_AIM_GET;
		}
	 }

	if (raw_shoot == 1)
		auto_aimdata->shoot_signal = AUTO_AIM_SHOOT_TURN_ON;
	else
		auto_aimdata->shoot_signal = AUTO_AIM_SHOOT_TURN_OFF;

	auto_aimdata->datafloat.d_yaw   = raw_yaw   / 10.0f;
	auto_aimdata->datafloat.d_pitch = raw_pitch / 10.0f;

	auto_aimdata->datafloat.d_yaw =
		auto_aimdata->datafloat.d_yaw * 0.6f +
		auto_aimdata->datafloat.last_d_yaw * 0.4f;

	auto_aimdata->datafloat.d_pitch =
		auto_aimdata->datafloat.d_pitch * 0.6f +
		auto_aimdata->datafloat.last_d_pitch * 0.4f;

	if (fabsf(auto_aimdata->datafloat.d_yaw) < 0.5f)
		auto_aimdata->datafloat.d_yaw = 0.0f;

	if (fabsf(auto_aimdata->datafloat.d_pitch) < 0.3f)
		auto_aimdata->datafloat.d_pitch = 0.0f;
		
	//每收到一帧，自增 auto_aim_rx_seq，并记录时间 auto_aim_last_rx_tick
	auto_aim_rx_seq++;
	auto_aim_last_rx_tick = HAL_GetTick();
}
