#ifndef __CAN_INTERRUPT_H
#define __CAN_INTERRUPT_H

#include "main.h"
#include "cmsis_os2.h"

/* 一帧 CAN 数据：标准 ID + 实际数据长度 + 8 字节数据
   len 记录硬件报告的 DLC（经典 CAN 0~8，单位字节）。
   未用到的字节由 push_frame_to_queue() 清零，避免上层读到栈上残留的脏数据。 */
typedef struct
{
    uint16_t std_id;
    uint8_t  len;
    uint8_t  data[8];
} can_rx_frame_t;

/* FreeRTOS 队列句柄（在 can_interrupt.c 中定义） */
extern osMessageQueueId_t can_rx_queue;

/* 接收队列初始化，在系统启动后、任务创建前调用 */
extern void can_rx_queue_init(void);

#endif
