#ifndef _REFE_H
#define _REFE_H
#include "main.h"
#define Send2NUC_can hfdcan2

typedef struct{
	
  uint16_t heat, heat_limit;
	
	uint8_t progress;
	
	uint16_t current_hp;
	
	uint8_t robot_status;
	
}refereeSystem_data;

extern refereeSystem_data referSystem_data_get;
extern void refereeSystem_task_create(void);
extern void refereeSystemTask(void *argument);
extern void parse_refereeSystem(refereeSystem_data *referSystem_data,uint8_t *data);
extern void RS_SendToNuc(uint8_t progress, uint16_t current_hp, uint8_t robot_status, uint8_t disengage_status);
#endif

