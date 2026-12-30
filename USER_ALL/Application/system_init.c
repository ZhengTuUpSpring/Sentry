#include "system_init.h"
#include "can_config.h"
#include "drive_6020.h"
#include "DT_remote.h"
#include "can_interrupt.h"
#include <stdio.h>
#include "string.h"
#include "drive_2006.h"
#include "drive_4310.h"
#include "drive_3508.h"
void sys_canInit()
{
	can_rx_queue_init();
	
	fdcan1_filter();
	fdcan2_filter();
	fdcan3_filter();
	
	DJImotor_ID_set(0x02,0x03,0x04,0x02);
	
  M6020_PID_Init();
	M2006_PIDInit();
	M3508_MotorPID_Init();
	DBUS_Init();
	motor_init();	
}
