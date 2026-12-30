#include "hipnuc_imu_task.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os2.h"
#include "can_config.h"
#include "fdcan.h"
/*创建HiPNUC 数据句柄*/
hipnuc_raw_t chassis_hipnuc_imu;

hipnuc_diag_t hipnuc_diag;

/*创建HiPNUC 任务句柄*/
osThreadId_t hipnuc_imu_taskHandle;

void hipnuc_imu_create(void)
{
    const osThreadAttr_t attr = {
        .name       = "hipnuc_imu_task",
        .stack_size = 512 * 4,
        .priority   = osPriorityHigh,
    };
    hipnuc_imu_taskHandle = osThreadNew(hipnuc_imu_task, NULL, &attr);
		
}
void vHiPNUC_Receive_IDLE_ISR(UART_HandleTypeDef* huart, hipnuc_raw_t *hipnuc_raw)
{
	(void)hipnuc_raw;
	hipnuc_diag.irq_cnt++;                              /* 诊断：中断确实进来了 */

	if( (__HAL_UART_GET_FLAG(huart,UART_FLAG_IDLE)!= RESET) )//判断串口dma接收是否处于空闲状态
	{
		hipnuc_diag.idle_cnt++;                         /* 诊断：命中的是 IDLE 而不是错误 */
		__HAL_UART_CLEAR_IDLEFLAG(huart);//清除DMA空闲中断标志位
                                                                   /* 旧IDLE方案 */
	}
}

void HiPNUC_UartError_Handler(UART_HandleTypeDef *huart)
{
	hipnuc_diag.err_cnt++;
	hipnuc_diag.err_code = HAL_UART_GetError(huart);

	/* 清掉残留错误标志，否则重新装 DMA 后会立刻再次进错误中断 */
	__HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_PEF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_OREF);

	/* 此时 RxState 已被 HAL 置回 READY，重新启动 DMA；若任务侧刚好已重启则返回 HAL_BUSY，忽略 */
	HiPNUC_DMA_ReArm(huart);   /* 重新装载 CIRCULAR DMA，并让任务丢弃半帧、tail 归零 */
}

/*创建HiPNUC 任务句柄*/
void hipnuc_imu_task(void *argument)
{
	HiPNUC_DMA_Init(&huart10, &chassis_hipnuc_imu);
  int16_t pitch;
	int16_t yaw;
	int16_t roll;
	int16_t z_gry;
	uint32_t last_send_tick = 0;

	for(;;)
	{
		/* 方案B：CIRCULAR DMA 环形缓冲，每拍把新进来的字节喂给状态机解析（DMA 永不停） */
		HiPNUC_Ring_Poll(&huart10, &chassis_hipnuc_imu);

		/* 发往下板的频率保持 100Hz(10ms)，与原逻辑一致 */
		if ((HAL_GetTick() - last_send_tick) >= 10U)
		{
			last_send_tick = HAL_GetTick();

			pitch = (int16_t )(chassis_hipnuc_imu.hi91.pitch*100);
			yaw = (int16_t )(chassis_hipnuc_imu.hi91.yaw*100);
			roll = (int16_t )(chassis_hipnuc_imu.hi91.roll*100);
			z_gry =(int16_t )(chassis_hipnuc_imu.hi91.gyr[2]*100);
			 float yaw_rel=yaw-90.0f;
			IMU_send_to_baseboard_chassis(pitch, yaw_rel, roll,z_gry);
		}

		osDelay(5);   /* 5ms 轮询：每拍从环形缓冲取增量字节解析，DMA 永不停 */
	}
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	if (huart->Instance == USART10)
	{
		hipnuc_diag.rx_cplt++;    /* 诊断：CIRCULAR 模式下每绕满 HIPNUC_RING_SIZE(512) 字节 +1，不是每帧 */
	}
}

void IMU_send_to_baseboard_chassis(int16_t pitch, int16_t yaw, int16_t roll,int16_t z_gyr)
{	
	  uint8_t IMU_send_data[8] = {0};
    IMU_send_data[0] = pitch >> 8;//高位先行
    IMU_send_data[1] = pitch;
    IMU_send_data[2] = yaw >> 8;
    IMU_send_data[3] = yaw;
    IMU_send_data[4] = roll >> 8;
    IMU_send_data[5] = roll;
    IMU_send_data[6] = z_gyr >> 8;
    IMU_send_data[7] = z_gyr;
		fdcanx_send_data(&SEND_DOWN_Board_can,Send_TO_BASEBOARD_IMU_ID, IMU_send_data,8);
}