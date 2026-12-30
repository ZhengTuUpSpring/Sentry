#include "refereeSystem_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os2.h"
#include "can_config.h"
#include "fdcan.h"
osThreadId_t refereeSystemTaskHandle;
refereeSystem_data referSystem_data_get;
void refereeSystem_task_create(void)
{
    const osThreadAttr_t attr = {
        .name       = "refereeSystemTask",
        .stack_size = 512 * 4,
        .priority   = osPriorityNormal,
    };
    refereeSystemTaskHandle = osThreadNew(refereeSystemTask, NULL, &attr);
}
uint8_t disengage;
void refereeSystemTask(void *argument)
{
	for (;;)
	{
		RS_SendToNuc(referSystem_data_get.progress,referSystem_data_get.current_hp,referSystem_data_get.robot_status,disengage);
	 osDelay(10);
	}
}
void parse_refereeSystem(refereeSystem_data *referSystem_data,uint8_t *data)
{
	 referSystem_data->progress = data[0];
	 referSystem_data->current_hp = (data[1] << 8) | data[2];
	 referSystem_data->robot_status = data[3];
	 referSystem_data->heat = (data[4] << 8) | (data[5]);
	 referSystem_data->heat_limit = (data[6]) << 8 | (data[7]);
}

void RS_SendToNuc(uint8_t progress, uint16_t current_hp, uint8_t robot_status, uint8_t disengage_status)
{
	uint8_t send_toNUC_data[8] = {0};
	
	send_toNUC_data[0] = progress;
	send_toNUC_data[1] = current_hp;
	send_toNUC_data[2] = current_hp >> 8;
	send_toNUC_data[3] = robot_status;
	send_toNUC_data[4] = disengage_status;
	
	fdcanx_send_data(&Send2NUC_can,send_toNUC_nav,send_toNUC_data,8) ;
}
