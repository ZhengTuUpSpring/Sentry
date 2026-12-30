#include "can_interrupt.h"
#include "fdcan.h"

/* 接收队列：容纳 32 帧，每帧 sizeof(can_rx_frame_t) 字节 */
#define CAN_RX_QUEUE_LEN   32
#define CAN_RX_QUEUE_MSG_SIZE sizeof(can_rx_frame_t)

osMessageQueueId_t can_rx_queue = NULL;

/* 队列属性 */
static const osMessageQueueAttr_t can_rx_queue_attr = {
    .name = "can_rx_queue",
};

/* 初始化接收队列 */
void can_rx_queue_init(void)
{
    can_rx_queue = osMessageQueueNew(CAN_RX_QUEUE_LEN, CAN_RX_QUEUE_MSG_SIZE, &can_rx_queue_attr);
}

/* 把一个接收帧塞进队列（中断上下文调用，非阻塞）
   dlc 是硬件给的 DLC 码。本工程全部走经典 CAN（0~8 字节），DLC 码与字节数相同；
   超过 8 的按 0 长度处理，让 dispatch_frame 丢掉（数据区只有 8 字节，不能装下）。
   另一件事：HAL_FDCAN_GetRxMessage 只写 DLC 对应的那几个字节，
   rx_data 其余位置是栈上残留，所以这里必须显式清零，不能整体拷 8 字节。 */
static void push_frame_to_queue(uint16_t std_id, const uint8_t *data, uint8_t dlc)
{
    can_rx_frame_t frame;
    uint8_t i;

    if (can_rx_queue == NULL)
        return;

    if (dlc > 8U)
    {
        dlc = 0U;
    }

    frame.std_id = std_id;
    frame.len    = dlc;

    for (i = 0U; i < 8U; i++)
    {
        frame.data[i] = (i < dlc) ? data[i] : 0U;
    }

    osMessageQueuePut(can_rx_queue, &frame, 0U, 0U);
}

/* FDCAN1 FIFO0 接收回调（摩擦轮L/R + trigger） */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    FDCAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];

		if (hfdcan ==&hfdcan1){
	
        while (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_header, rx_data) == HAL_OK)
        {
            push_frame_to_queue((uint16_t)rx_header.Identifier, rx_data, (uint8_t)rx_header.DataLength);
        }
			}
		else if(hfdcan==&hfdcan2){
		    while (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_header, rx_data) == HAL_OK)
        {
            push_frame_to_queue((uint16_t)rx_header.Identifier, rx_data, (uint8_t)rx_header.DataLength);
        }
		}
		else if(hfdcan==&hfdcan3){
		    while (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_header, rx_data) == HAL_OK)
        {
            push_frame_to_queue((uint16_t)rx_header.Identifier, rx_data, (uint8_t)rx_header.DataLength);
        }
		}
    hfdcan->ErrorCode = HAL_FDCAN_ERROR_NONE; 
}

/* FDCAN1 FIFO1 接收回调（yaw 6020 + pitch 4310） */
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs)
{
    FDCAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];

		if (hfdcan == &hfdcan1)
		{
				while (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO1, &rx_header, rx_data) == HAL_OK)
				{
						push_frame_to_queue((uint16_t)rx_header.Identifier, rx_data, (uint8_t)rx_header.DataLength);
				}
		}
}

void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs)
{
    if ((ErrorStatusITs & FDCAN_IT_BUS_OFF) == 0U)
    {
        return;
    }

    HAL_FDCAN_Stop(hfdcan);
    HAL_FDCAN_Start(hfdcan);
}
