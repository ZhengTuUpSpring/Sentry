#ifndef VTM_TASK_H
#define VTM_TASK_H

#include "main.h"
#include "cmsis_os2.h"
/* VTM03 遥控器接收任务句柄 */

extern osThreadId_t vtm_task_handle;

extern void vtm_task_create(void);
extern void vtm_task(void *argument);

/* USART1 接收事件回调（在 HAL_UARTEx_RxEventCallback 里转发） */
extern void VTM_UartRxEvent(uint16_t Size);

#endif
