#ifndef __SEND2DOWN_BOARD_TASK_H
#define __SEND2DOWN_BOARD_TASK_H

#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"
/* 遥控器转发任务句柄 */
extern osThreadId_t send2down_board_task_handle;

extern void send2down_board_task_create(void);
extern void send2down_board_task(void *argument);

#endif
