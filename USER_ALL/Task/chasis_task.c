#include "chasis_task.h"
#include "arm_math.h"
#include "stdio.h"
#include "FreeRTOS.h"
#include "Task.h"
#include "queue.h"
#include "cmsis_os2.h"
#include "RC_control.h"
#include "chassis_control.h"
#include "4310_control.h"
#include "apply_4310.h"
#include "receive_task.h"
#include "string.h"
#include "math.h"
#include "limit_power_control.h"
#include "nav_task.h"
#include "chassis_angle_calculation.h"
#include "Judging_System_Handler.h" 
#include "rc_dbus.h"
#include "BMI088.h"
/* define thread handle */
TaskHandle_t chassis_taskHandle;				// main thread
TaskHandle_t chassis_YawtaskHandle;
volatile int16_t x_speed=0,y_speed=0,z_speed=0,chassis_Yaw_acc=0;
volatile float chassis_Yaw=0.0f;

float chassis_yaw_ref_pos=0;
int16_t angle_rotation_get;
uint8_t pos_get_flag = 1;
void Chassis_TaskInit(void)
{
	BaseType_t xRetruned;
	chassis_taskHandle = NULL;
	
	xRetruned = xTaskCreate(
		Chassis_Task,
		"chassis_task",
		300,
		NULL,
		osPriorityRealtime7,
		&chassis_taskHandle
	);
	while(xRetruned!=pdPASS){}	;	
		
  xRetruned = xTaskCreate(
		chassis_Yaw_task,
		"chassis_Yaw_task",
		300,
		NULL,
		osPriorityRealtime7,
		&chassis_YawtaskHandle
	);
	while(xRetruned!=pdPASS){}	;	
}

void Chassis_Task(void *argument)
{
    Chassis_Init();
		Chassis_Power_Modul_Init(&Chassis_Power_Modul); 
    TickType_t xLastWakeTime = xTaskGetTickCount();

    int16_t x_speed_old = 0, y_speed_old = 0, z_speed_old = 0;
    int16_t x_speed_ref = 0, y_speed_ref = 0, z_speed_ref = 0;

    uint8_t  s2_prev = 0;       /* 上次 s2 挡位 */
    uint8_t  s1_prev = 0xFF;    /* 上次 s1 挡位（0xFF 保证上电首轮触发一次复位） */
			float x_nav_speed;
	  float y_nav_speed;
	
		float z_yaw_speed;
		static uint8_t nav_heading_locked = 0;
    for(;;)
    {
		SuperCap_Modify(&Chassis_Power_Modul,POWER_CONTROL);

        x_speed_old = x_speed_ref;
        y_speed_old = y_speed_ref;
        z_speed_old = z_speed_ref;

        x_speed_ref = -apply_deadzone(rc.ch1);
        y_speed_ref = -apply_deadzone(rc.ch0);

        chassis_Yaw = apply_deadzone(rc.ch2);
        z_speed_ref = apply_deadzone(rc.roller)*0.8f;  

        x_speed = x_speed_old * 0.7 + x_speed_ref * 0.3;
        y_speed = y_speed_old * 0.7 + y_speed_ref * 0.3;
        z_speed = z_speed_old * 0.7 + z_speed_ref * 0.3;	

        uint8_t cur_s1 = (uint8_t)rc.s1;
        uint8_t cur_s2 = (uint8_t)rc.s2;
				x_nav_speed=auto_nav.dataint16_t.linear_x/E_P;
				y_nav_speed=auto_nav.dataint16_t.linear_y/E_P;
				
        if (s1_prev != cur_s1 || s2_prev != cur_s2) {
            s1_prev = cur_s1;
            s2_prev = cur_s2;

        }

				if(rc.s1==1){
        if(rc.s2==1)
				{
				z_yaw_speed=2500;
				} 
        else
				{
				z_yaw_speed=z_speed*4;
				}				
				 chassis_nav_auto(-x_speed, y_speed,z_yaw_speed);
				}
				else if(rc.s1==2){
					if(rc.s2==1){
				chassis_nav_auto(x_nav_speed,y_nav_speed,0);}
         else if(rc.s2==2){		
					 chassis_nav_auto(x_nav_speed,y_nav_speed,2500);
//			 chassis_nav_auto(-x_speed,y_speed,2500);
				 }
				 else {Chassis_WheatWheel_Solution(x_speed*9,y_speed*9,z_speed*4);}
				}	
				else {Chassis_WheatWheel_Solution(x_speed*9,y_speed*9,z_speed*4);}
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(10));
    }
}
 void chassis_Yaw_task(void *argument)
 {
		YAW_4310motor_init();
		 float yaw_flag;
	 float get_angle=DM_4310.para.pos;
		for(;;)
    {
//			disable_motor_mode(&hcan2,DM_4310.id,MIT_MODE);
		motor1_init(&DM_4310);
		if(rc.s1==1){
		if(rc.s2==1)
		{
			if(base_con.get==1)
			{
				yaw_flag=1;
			}
			else{
			yaw_flag=2;
			}
		}
		else {yaw_flag=2;}
		}
		else if(rc.s1==2)
		{

		}
		else {yaw_flag=2;}
//		        mit_ctrl(&hcan1, &DM_4310, DM_4310.id,
//                 0.0f, 0.0f, 0.0f, YAW_KD, 0.0f);
chassis_yaw_lock_control(yaw_flag);
	 vTaskDelay(10);
	}
 }
