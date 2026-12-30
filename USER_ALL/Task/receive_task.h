#ifndef REC_H
#define REC_H

#include "cmsis_os2.h"

/* 接收解析任务句柄 */
extern osThreadId_t receive_task_handle;

/* 自瞄标志位发送任务句柄（0x230 → 下板） */
extern osThreadId_t aim_flag_send_task_handle;

/* 创建接收解析任务 */
extern void receive_task_create(void);
extern void debug_task_create(void);
extern void aim_flag_send_task_create(void);
extern void NUC_speed_send_to_baseBoard(int16_t PointX, int16_t PointY, int16_t PointZ, int16_t Control_mode);
#endif
