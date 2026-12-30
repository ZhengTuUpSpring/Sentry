#ifndef __HIPNUC_IMU_TASK_H 
#define __HIPNUC_IMU_TASK_H

#include "hipnuc_dec.h"
#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "task.h"
#include "queue.h"

/*创建HiPNUC 数据句柄*/
extern hipnuc_raw_t chassis_hipnuc_imu;

/* IMU 接收诊断结构体（类型定义在 hipnuc_dec.h，实体在 hipnuc_imu_task.c） */
extern hipnuc_diag_t hipnuc_diag;

/*创建HiPNUC 任务句柄*/
extern osThreadId_t hipnuc_imu_taskHandle;

/*创建HIPNUC 空闲中断服务函数*/
extern void hipnuc_imu_create(void);
extern void vHiPNUC_Receive_IDLE_ISR(UART_HandleTypeDef* huart, hipnuc_raw_t *hipnuc_raw);
/* USART10 错误中断恢复（由 DT_remote.c 的 HAL_UART_ErrorCallback 调用） */
extern void HiPNUC_UartError_Handler(UART_HandleTypeDef *huart);
extern void hipnuc_imu_task(void *argument);

extern void IMU_send_to_baseboard_chassis(int16_t pitch, int16_t yaw, int16_t roll,int16_t z_gyr);
#endif
