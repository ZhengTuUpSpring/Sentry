#include "auto_chassis_task.h"
#include "FreeRTOS.h"
#include "Task.h"
#include "queue.h"
#include "cmsis_os2.h"
#include "limit_power_control.h"
#include "nav_task.h"
#include "chassis_control.h"
#include "4310_control.h"
#include "Judging_System_Handler.h" 
#include "nav_task.h"
#include "receive_task.h"
TaskHandle_t auto_chassis_taskHandle;	
TaskHandle_t yaw_auto_taskHandle;
void AUTO_Chassis_TaskInit(void)
{
	BaseType_t xRetruned;
	auto_chassis_taskHandle = NULL;
	
	xRetruned = xTaskCreate(
		Auto_chassis_Task,
		"chassis_task",
		300,
		NULL,
		osPriorityRealtime7,
		&auto_chassis_taskHandle
	);
	while(xRetruned!=pdPASS){}	;	
		
	xRetruned = xTaskCreate(
		yaw_auto_task,
		"yaw_auto_task",
		300,
		NULL,
		osPriorityRealtime7,
		&yaw_auto_taskHandle
	);
	while(xRetruned!=pdPASS){}	;	
}
void Auto_chassis_Task(void *argument)
{
    Chassis_Init();
		Chassis_Power_Modul_Init(&Chassis_Power_Modul); 
	
		float x_nav_speed;
	  float y_nav_speed;
	  uint16_t motor_init_tick = 0;
		float yaw_speed;
	  for(;;)
    {
			SuperCap_Modify(&Chassis_Power_Modul,POWER_CONTROL);
	
				if(JudgSysHandle.sys.game_status.game_progress==MATCH_STATUS_IN_PROGRESS){
					
							 x_nav_speed=auto_nav.dataint16_t.linear_x/E_P;
							 y_nav_speed=auto_nav.dataint16_t.linear_y/E_P;
						if(auto_nav.dataint16_t.chassis_mode==2) {
							yaw_speed=2500;
           }
						else if(auto_nav.dataint16_t.chassis_mode==1){
							yaw_speed=0;
						}
						else {
							yaw_speed=0;
							}
					chassis_nav_auto(-x_nav_speed,-y_nav_speed,yaw_speed);
			}
        vTaskDelay(10);
    }
}
void yaw_auto_task(void *argument)
{
		YAW_4310motor_init();
		float yaw_flag;
		for(;;)
    {
		motor1_init(&DM_4310);
    if(base_con.get==1){yaw_flag=1;}
		else {yaw_flag=2;}
		chassis_yaw_lock_control(yaw_flag);
	 vTaskDelay(10);
	}
}