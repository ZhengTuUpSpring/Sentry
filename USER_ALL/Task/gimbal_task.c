#include "gimbal_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os2.h"
#include "auto_control.h"
#include "drive_6020.h"
#include "drive_4310.h"
#include "fdcan.h"
#include "DT_remote.h"

osThreadId_t gimbal_task_handle;
osThreadId_t auto_aim_gimbal_handle;
void gimbal_task_create(void)
{
    const osThreadAttr_t attr = {
        .name       = "gimbal_task",
        .stack_size = 512 * 4,
        .priority   = osPriorityRealtime,   /* 控制输出时刻优先：高于 receive(High)，避免回帧解析抢占控制拍 */
    };
    gimbal_task_handle = osThreadNew(gimbal_task, NULL, &attr);
		
//		    const osThreadAttr_t app = {
//        .name       = "auto_aim_gimbal_task",
//        .stack_size = 512 * 4,
//        .priority   = osPriorityHigh,
//    };
//    auto_aim_gimbal_handle = osThreadNew(auto_aim_gimbal_task, NULL, &app);
		
}

    static rc_angle_integrator_t yaw_it = {
        .angle = 0.0f,                /* 上电时用 ref_angle 真值初始化，见 gimbal_task 入口 */
        .max_speed = RC_YAW_MAX_SPEED_DEG,
        .min_angle = -180.0f,         /* yaw 可连续旋转，不做绝对角 clamp */
        .max_angle =  180.0f,         /* min/max 相等则 RC_AngleIntegrate 里不生效 */
        .deadband = RC_ANGLE_DEADBAND,
    };
    static rc_angle_integrator_t pitch_it = {
        .angle = pitch_offset,
        .max_speed = RC_PITCH_MAX_SPEED_DEG,
        .min_angle = PITCH_MIN,
        .max_angle = PITCH_MAX,
        .deadband = RC_ANGLE_DEADBAND,
    };
		
/* 自瞄相关目标角（由本任务独占维护） */
float autoAimYawSetAngle   = yaw_offset;
float autoAimPitchSetAngle = pitch_offset;
float autoAimPitchGetAngle = pitch_offset;
float autoAimYawGetAngle   = yaw_offset;
#include <stdbool.h>
bool motor1_init(motor_t *motor1)
{
  if(!motor1) return false;
  if(motor1->para.state != 0x01)
  {
    enable_motor_mode(&pitch_can,pitch_4310_motor.id, MIT_MODE);
    osDelay(10);          /* 等电机完成模式切换，否则本轮 pos-vel 帧会落在切换窗口里 */
    return true;
  }else return false;
}

void gimbal_task(void *argument)
{

	float target_yaw=yaw_offset;
	disable_motor_mode(&pitch_can,pitch_4310_motor.id,MIT_MODE);
	float pitch_target=pitch_offset;
	static uint8_t auto_aim_active = 0;
	static uint32_t last_auto_aim_rx_seq = 0;
	static uint32_t auto_aim_lose_start_time = 0;
	static uint8_t auto_aim_has_received = 0;
	static uint8_t auto_aim_scan_seeded = 0;
	static uint8_t auto_aim_branch_active = 0;
	debugerr.yaw_set= yaw_offset;
	debugerr.pitch_set=pitch_offset;
	debugerr.yaw_target_cur=0.0f;
	for (;;)
	{ 
		
		motor1_init(&pitch_4310_motor);
		
			 if(remoter.rc.s1==2){
				 if(remoter.rc.s2==1){
					auto_aim_has_received  = 0U;   // 补：退出时清状态，不靠下次初始化兜底
					auto_aim_active        = 0U;
					auto_aim_lose_start_time = 0U;
				  auto_aim_branch_active =0;
				  Yaw_Motor_Control_V2(debugerr.yaw_set);
				  pitch_mit_control(debugerr.pitch_set);

					 }
				 else {
				 				Yaw_Motor_Control_V2(yaw_offset);
		   pitch_mit_control(pitch_offset);
				 }
         }
			 else if(remoter.rc.s1==3)
			 {
			if(remoter.rc.s2==2){

				Yaw_Motor_Control_V2(yaw_offset);
				pitch_mit_control(debugerr.pitch_set);
				}
			 else {
				 				Yaw_Motor_Control_V2(yaw_offset);
		   pitch_mit_control(pitch_aim_test);
////				 send_to_6020(debugerr.yaw_target_cur);
////				 Yaw_Motor_Control_V2(debugerr.yaw_set);
////				 pitch_mit_control(pitch_target);
//				 pitch_target = RC_AngleIntegrate(&pitch_it, remoter.rc.ch[3], 0.002f);

//			 int16_t ch2 = apply_deadzone(remoter.rc.ch[2], RC_ANGLE_DEADBAND);
//			 target_yaw += (ch2 * yaw_sensitiy);
//			 debugerr.yaw_target=target_yaw;
//				 
//				debugerr.pitch_target=pitch_target; 
//	   Yaw_Motor_Control_V2(target_yaw);
////				mit_ctrl (&pitch_can,pitch_4310_motor.id,0,0,0.0f,0,debugerr.pitch_set);
//		   pitch_mit_control(pitch_target);

			 }
			 }

//			pitch_target = RC_AngleIntegrate(&pitch_it, remoter.rc.ch[1], 0.005f);

//			 int16_t ch0 = apply_deadzone(remoter.rc.ch[0], RC_ANGLE_DEADBAND);
//			 target_yaw += (ch0 * yaw_sensitiy);

//		   Yaw_Motor_Control_V2(yaw_offset);
//		   pitch_mit_control(pitch_target);
		
		if(remoter.rc.s1==1)
      {
						uint32_t now_tick = HAL_GetTick();
			uint8_t auto_aim_state = GetAutoAIM();
	   //超时判断
			uint8_t auto_aim_timeout =
				(auto_aim_active != 0U) &&
				(auto_aim_last_rx_tick != 0U) &&
				((now_tick - auto_aim_last_rx_tick) > AUTO_AIM_TIMEOUT_MS);

			if(auto_aim_branch_active == 0U)
			{
				auto_aim_branch_active = 1U;
				auto_aim_has_received = 0U;
				auto_aim_active = 0U;
				auto_aim_scan_seeded = 0U;
				auto_aim_lose_start_time = 0U;
				last_auto_aim_rx_seq = auto_aim_rx_seq;
			}
			
				//目标正常存在且没超时，就进入跟踪  
			if((auto_aim_state == AUTO_AIM_GET) && (auto_aim_timeout == 0U)){				
				
				auto_aim_has_received = 1;
				auto_aim_active = 1;
				
	//							last_autoaim_time = HAL_GetTick();
				auto_aim_lose_start_time = 0;
				auto_aim_scan_seeded = 0U;
				 //只有当 auto_aim_rx_seq 变化，也就是“真的来了新视觉帧”时，才更新一次目标角
				if(last_auto_aim_rx_seq != auto_aim_rx_seq)
				{
					last_auto_aim_rx_seq = auto_aim_rx_seq;
					
					autoAimPitchGetAngle = pitch_4310_motor.para.pos;
					autoAimYawGetAngle = yaw_gimbal_motor.basic_data.ref_angle;
											
					autoAimYawSetAngle = autoAimYawGetAngle -(auto_aim.datafloat.d_yaw);
					autoAimPitchSetAngle = autoAimPitchGetAngle + (auto_aim.datafloat.d_pitch);

					autoAimYawSetAngle = Float_Limit(autoAimYawSetAngle, YAW_MIN_ANGLE_DEG, YAW_MAX_ANGLE_DEG);
					autoAimPitchSetAngle = Float_Limit(autoAimPitchSetAngle, PITCH_MIN, PITCH_MAX);
				}
			debugerr.yaw_target=autoAimYawSetAngle;
				debugerr.pitch_target=autoAimPitchSetAngle;
				Yaw_Motor_Control_V2(autoAimYawSetAngle);
			pitch_mit_control(autoAimPitchSetAngle);

			}
			//如果目标丢了，或者视觉断流超时了，就进入丢失流程
			else if(auto_aim_has_received && ((auto_aim_state == AUTO_AIM_LOSE) ||
				(auto_aim_timeout != 0U)))
			{
				uint32_t lose_duration;

				if(auto_aim_lose_start_time == 0)
				{
					auto_aim_lose_start_time = now_tick;
				}
				lose_duration = now_tick - auto_aim_lose_start_time;

//							uint32_t lose_duration = HAL_GetTick() - last_autoaim_time;
				 //先保持 这段时间里继续追最后一次锁定目标
				if(lose_duration <= AUTOAIM_HOLD_MS)
				{
				Yaw_Motor_Control_V2(autoAimYawSetAngle);
					pitch_mit_control(autoAimPitchSetAngle);
				}
				//再扫描
				else 
				{
					if(auto_aim_scan_seeded == 0U)
					{
	//									yaw_set = autoAimYawSetAngle;
	//									pitch_set = autoAimPitchSetAngle;
						auto_aim_scan_seeded = 1U;
					}

//							Yaw_Scan_Control();
//								pitch_con();
				}
			}
			else if(auto_aim_has_received == 0)
			{
				auto_aim_active = 0;
				auto_aim_scan_seeded = 0U;
//								Yaw_Scan_Control();
//									pitch_con();

			}
			}	

       osDelay(2);
		 }			 
	}

void auto_aim_gimbal_task(void *argument)
{
	static uint8_t auto_aim_active = 0;
	static uint32_t last_auto_aim_rx_seq = 0;
	static uint32_t auto_aim_lose_start_time = 0;
	static uint8_t auto_aim_has_received = 0;
	static uint8_t auto_aim_scan_seeded = 0;
	static uint8_t auto_aim_branch_active = 0;
	for(;;)
	{
		 motor1_init(&pitch_4310_motor);
		 if(remoter.rc.s1==2){
			 if(remoter.rc.s2==2){
		uint32_t now_tick = HAL_GetTick();
		uint8_t auto_aim_state = GetAutoAIM();
//超时判断
		uint8_t auto_aim_timeout =
			(auto_aim_active != 0U) &&
			(auto_aim_last_rx_tick != 0U) &&
			((now_tick - auto_aim_last_rx_tick) > AUTO_AIM_TIMEOUT_MS);

		if(auto_aim_branch_active == 0U)
		{
			auto_aim_branch_active = 1U;
			auto_aim_has_received = 0U;
			auto_aim_active = 0U;
			auto_aim_scan_seeded = 0U;
			auto_aim_lose_start_time = 0U;
			last_auto_aim_rx_seq = auto_aim_rx_seq;
		}
		
			//目标正常存在且没超时，就进入跟踪  
		if((auto_aim_state == AUTO_AIM_GET) && (auto_aim_timeout == 0U)){				
			
			auto_aim_has_received = 1;
			auto_aim_active = 1;
			
//							last_autoaim_time = HAL_GetTick();
			auto_aim_lose_start_time = 0;
			auto_aim_scan_seeded = 0U;
			 //只有当 auto_aim_rx_seq 变化，也就是“真的来了新视觉帧”时，才更新一次目标角
			if(last_auto_aim_rx_seq != auto_aim_rx_seq)
			{
				last_auto_aim_rx_seq = auto_aim_rx_seq;
				
				autoAimPitchGetAngle = pitch_4310_motor.para.pos;
				autoAimYawGetAngle = yaw_gimbal_motor.basic_data.ref_angle;
										
				autoAimYawSetAngle = autoAimYawGetAngle +(auto_aim.datafloat.d_yaw);
				autoAimPitchSetAngle = autoAimPitchGetAngle + (auto_aim.datafloat.d_pitch);

				autoAimYawSetAngle = Float_Limit(autoAimYawSetAngle, YAW_MIN_ANGLE_DEG, YAW_MAX_ANGLE_DEG);
				autoAimPitchSetAngle = Float_Limit(autoAimPitchSetAngle, PITCH_MIN, PITCH_MAX);
			}

			Yaw_Motor_Control_V2(autoAimYawSetAngle);
		pitch_mit_control(autoAimPitchSetAngle);

		}
		//如果目标丢了，或者视觉断流超时了，就进入丢失流程
		else if(auto_aim_has_received && ((auto_aim_state == AUTO_AIM_LOSE) ||
			(auto_aim_timeout != 0U)))
		{
			uint32_t lose_duration;

			if(auto_aim_lose_start_time == 0)
			{
				auto_aim_lose_start_time = now_tick;
			}
			lose_duration = now_tick - auto_aim_lose_start_time;

//							uint32_t lose_duration = HAL_GetTick() - last_autoaim_time;
			 //先保持 这段时间里继续追最后一次锁定目标
			if(lose_duration <= AUTOAIM_HOLD_MS)
			{
				Yaw_Motor_Control_V2(autoAimYawSetAngle);
						pitch_mit_control(autoAimPitchSetAngle);
			}
			//再扫描
			else 
			{
				if(auto_aim_scan_seeded == 0U)
				{
//									yaw_set = autoAimYawSetAngle;
//									pitch_set = autoAimPitchSetAngle;
					auto_aim_scan_seeded = 1U;
				}

								Yaw_Scan_Control();
								pitch_con();
			}
		}
		else if(auto_aim_has_received == 0)
		{
			auto_aim_active = 0;
			auto_aim_scan_seeded = 0U;
							Yaw_Scan_Control();
								pitch_con();

		}
	}
			 else {
    auto_aim_has_received  = 0U;   // 补：退出时清状态，不靠下次初始化兜底
    auto_aim_active        = 0U;
    auto_aim_lose_start_time = 0U;
				 auto_aim_branch_active =0;
				  Yaw_Motor_Control_V2(yaw_offset);
				 pitch_mit_control(pitch_offset);
			 }
}
 }
}
