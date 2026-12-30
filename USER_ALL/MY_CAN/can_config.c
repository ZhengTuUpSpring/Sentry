#include "can_config.h"
#include "fdcan.h"

//FDCAN1的掩码和开启
// 五个电机全部走 FDCAN1（标准帧）：
//   摩擦轮L 0x202 / 摩擦轮R 0x203 / trigger 0x204  -> FIFO0
//   yaw 6020 0x205 / pitch 4310 0x00                -> FIFO1
void fdcan1_filter(void)
{
  /* 必须显式清零：RxBufferIndex / IsCalibrationMsg 若不赋值会把栈上垃圾值交给 HAL */
  FDCAN_FilterTypeDef FDCAN1_RXFilter = {0};

  // ---- Filter 0: 摩擦轮 L (0x202) -> FIFO0 ----
  FDCAN1_RXFilter.IdType       = FDCAN_STANDARD_ID;
  FDCAN1_RXFilter.FilterIndex  = 0;
  FDCAN1_RXFilter.FilterType   = FDCAN_FILTER_MASK;
  FDCAN1_RXFilter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  FDCAN1_RXFilter.FilterID1    = CAN_3508_M2_ID;   // 0x202
  FDCAN1_RXFilter.FilterID2    = 0x7FF;            // 掩码全 1，精确匹配
  HAL_FDCAN_ConfigFilter(&hfdcan1, &FDCAN1_RXFilter);

  // ---- Filter 1: 摩擦轮 R (0x203) -> FIFO0 ----
  FDCAN1_RXFilter.FilterIndex  = 1;
  FDCAN1_RXFilter.FilterID1    = CAN_3508_M3_ID;   // 0x203
  HAL_FDCAN_ConfigFilter(&hfdcan1, &FDCAN1_RXFilter);

  // ---- Filter 2: trigger 拨弹 (0x204) -> FIFO0 ----
  FDCAN1_RXFilter.FilterIndex  = 2;
  FDCAN1_RXFilter.FilterID1    = CAN_TRIGGER_MOTOR_ID; // 0x204
  HAL_FDCAN_ConfigFilter(&hfdcan1, &FDCAN1_RXFilter);

  // ---- Filter 3: yaw 6020 (0x206) -> FIFO1 ----
  FDCAN1_RXFilter.FilterIndex  = 3;
  FDCAN1_RXFilter.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
  FDCAN1_RXFilter.FilterID1    = CAN_YAW_ID;       // 0x206 yaw 6020
  HAL_FDCAN_ConfigFilter(&hfdcan1, &FDCAN1_RXFilter);

  // ---- Filter 4: pitch DM4310 (0x03) -> FIFO1 ----
  FDCAN1_RXFilter.FilterIndex  = 4;
  FDCAN1_RXFilter.FilterID1    = CAN_PITCH_4310_ID; // 0x03
  HAL_FDCAN_ConfigFilter(&hfdcan1, &FDCAN1_RXFilter);

  // 全局过滤：拒绝未匹配的标准/扩展帧、远程帧
  HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
  // 打开 FIFO0 和 FIFO1 的新消息中断
  HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO1_NEW_MESSAGE | FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_PASSIVE | FDCAN_IT_ARB_PROTOCOL_ERROR | FDCAN_IT_DATA_PROTOCOL_ERROR, 0);
  HAL_FDCAN_Start(&hfdcan1);   //开启FDCAN1
}

//FDCAN2的掩码和开启（视觉 0x105 + 小电脑导航 0x520）
void fdcan2_filter(void)
{
  FDCAN_FilterTypeDef FDCAN2_RXFilter = {0};

  /* Filter 0: 视觉 0x105 -> FIFO0 */
  FDCAN2_RXFilter.IdType       = FDCAN_STANDARD_ID;
  FDCAN2_RXFilter.FilterIndex  = 0;
  FDCAN2_RXFilter.FilterType   = FDCAN_FILTER_MASK;
  FDCAN2_RXFilter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  FDCAN2_RXFilter.FilterID1    = AIM_CAN_REV_ID;        /* 0x105 */
  FDCAN2_RXFilter.FilterID2    = 0x7FF;                 /* 掩码全 1，精确匹配 */
  HAL_FDCAN_ConfigFilter(&hfdcan2, &FDCAN2_RXFilter);

  /* Filter 1: 小电脑导航 0x520 -> FIFO0 */
  FDCAN2_RXFilter.FilterIndex  = 1;
  FDCAN2_RXFilter.FilterID1    = NAV_CAN_REV_ID;        /* 0x520 */
  HAL_FDCAN_ConfigFilter(&hfdcan2, &FDCAN2_RXFilter);

  HAL_FDCAN_ConfigGlobalFilter(&hfdcan2, FDCAN_REJECT, FDCAN_REJECT,
                               FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
  HAL_FDCAN_ActivateNotification(&hfdcan2,
      FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_PASSIVE |
      FDCAN_IT_ARB_PROTOCOL_ERROR | FDCAN_IT_DATA_PROTOCOL_ERROR, 0);
  HAL_FDCAN_Start(&hfdcan2);
}


//FDCAN3的掩码和开启（上板 getDOWN_Board_message 0x500）
void fdcan3_filter(void)
{
  FDCAN_FilterTypeDef FDCAN3_RXFilter = {0};
  //配置RX滤波器   
  FDCAN3_RXFilter.IdType=FDCAN_STANDARD_ID;                       //标准ID
  FDCAN3_RXFilter.FilterIndex=0;                                  //滤波器索引                   
  FDCAN3_RXFilter.FilterType=FDCAN_FILTER_MASK;                   //滤波器类型 掩码模式，与下面的有关联，使用范围模式时，对ID的识别范围需要再下面进行详细的填写
  FDCAN3_RXFilter.FilterConfig=FDCAN_FILTER_TO_RXFIFO0;           //过滤器0关联到FIFO0  
  FDCAN3_RXFilter.FilterID1=getDOWN_Board_message;                //上板 0x500
  FDCAN3_RXFilter.FilterID2=0x7FF;                                //掩码全1 → 精确匹配该 ID

  HAL_FDCAN_ConfigFilter(&hfdcan3,&FDCAN3_RXFilter);              //将上述配置到CAN3
  // 后面四个参数分别 拒绝未匹配的标准数据帧 拒绝未匹配的扩展数据帧 拒绝标准远程帧 拒绝扩展远程帧
  HAL_FDCAN_ConfigGlobalFilter(&hfdcan3, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
  HAL_FDCAN_ActivateNotification(&hfdcan3,FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_PASSIVE | FDCAN_IT_ARB_PROTOCOL_ERROR | FDCAN_IT_DATA_PROTOCOL_ERROR,0);
  
  HAL_FDCAN_Start(&hfdcan3);                               //开启FDCAN3

}
//经典can发送函数
uint8_t fdcanx_send_data(fd_can *hfdcan, uint16_t id, uint8_t *data, uint32_t len)
{
    FDCAN_TxHeaderTypeDef pTxHeader;

    if (len > data_len) return 1;             

    pTxHeader.Identifier          = id;
    pTxHeader.IdType              = FDCAN_STANDARD_ID;
    pTxHeader.TxFrameType         = FDCAN_DATA_FRAME;
    pTxHeader.DataLength          = (uint32_t)len; 
    pTxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    pTxHeader.BitRateSwitch       = FDCAN_BRS_OFF;
    pTxHeader.FDFormat            = FDCAN_CLASSIC_CAN;
    pTxHeader.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    pTxHeader.MessageMarker       = 0;

    return (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &pTxHeader, data) != HAL_OK) ? 1 : 0;
}
/*发射电机发送电流函数*/
void send_to_shootmotor(int16_t motor1, int16_t motor2, int16_t trigger_motor)
{
	uint8_t shoot_can_send_data[data_len]={0};
	
	shoot_can_send_data[0]=0 >> 8;
	shoot_can_send_data[1]=0;
	shoot_can_send_data[2]=motor1 >> 8;
	shoot_can_send_data[3]=motor1;
	shoot_can_send_data[4]=motor2 >> 8;
	shoot_can_send_data[5]=motor2;
	shoot_can_send_data[6]=trigger_motor >> 8;
	shoot_can_send_data[7]=trigger_motor;
	
  fdcanx_send_data(&shoot_can, STDID_1, shoot_can_send_data, 8);
}
/*给6020电机发控制指令接口*/
void send_to_6020(int16_t cur_val)
{
	
	uint8_t data[8];

	data[0] = 0;
	data[1] = 0;
	data[2] = (uint8_t)(cur_val >> 8);
	data[3] = (uint8_t)(cur_val);
	data[4] = 0;
	data[5] = 0;
	data[6] = 0;
	data[7] = 0;

	fdcanx_send_data(&yaw_can, ID_6020Cflag1, data, 8); 
}
//后面要加全向感知标志位夹在这里发给
//void Aim_Signal_send_to_baseboard (uint8_t flag,int16_t bigyaw_angle)
//{
//	uint8_t data[8];

//	data[0] = (uint8_t)(flag >> 8);
//	data[1] = (uint8_t)flag;
//	data[2] = (uint8_t)bigyaw_angle>>8;
//	data[3] = (uint8_t)bigyaw_angle;
//	data[4] = 0;
//	data[5] = 0;
//	data[6] = 0;
//	data[7] = 0;
//	
//	fdcanx_send_data(&hfdcan3, Send_TO_AIMflag, data, 8);
//}
void Aim_Signal_send_to_baseboard(uint16_t flag, int16_t bigyaw_angle)
{
    uint8_t data[8] = {0};
    uint16_t angle = (uint16_t)bigyaw_angle;

    data[0] = (uint8_t)(flag >> 8);
    data[1] = (uint8_t)(flag & 0xFF);
    data[2] = (uint8_t)(angle >> 8);
    data[3] = (uint8_t)(angle & 0xFF);
    data[4] = 0;
    data[5] = 0;
    data[6] = 0;
    data[7] = 0;

    fdcanx_send_data(&hfdcan3, Send_TO_AIMflag, data, 8);
}
