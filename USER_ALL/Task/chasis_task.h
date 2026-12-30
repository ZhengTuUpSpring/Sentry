#ifndef _CHASIS_H
#define _CHASIS_H

#include "main.h"

extern void Chassis_Task(void *argument);
extern void Chassis_TaskInit(void);
extern void Yaw_Watchdog_Task(void *argument);
extern void Yaw_Watchdog_TaskInit(void);
extern void YawDM_Gimbal_ControlOfIMU(float real_angle ,float Yaw_target_angle);
extern  void chassis_Yaw_task(void *argument);
#endif
